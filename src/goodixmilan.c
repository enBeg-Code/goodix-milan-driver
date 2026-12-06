/*
 * Goodix Milan (GXFP3200) SPI fingerprint sensor driver for libfprint
 *
 * Supports:
 *   - Chip ID 0x2202xx (Milan F, 108x88 px, e.g. ASUSPRO P5440FA / ExpertBook P5440)
 *   - Chip ID 0x2208xx (Milan Type 2, 176x54 px, e.g. ASUS ZenBook Flip S UX370UAR / Q325UAR)
 *
 * 12-bit, match-on-host. Protocol reverse engineered from the ASUS Windows UMDF
 * driver (gfspi.dll):
 *
 *   read(addr, n):     CS[F0 aH aL]   CS[F1 | read n]
 *   write16(addr, v):  CS[F0 aH aL 00 01 vH vL]
 *   cmd(c):            CS[c]             C0 = idle, C2 = start image capture
 *
 *   Capture: C0, clear IRQ (0x124), mode registers, C2, 0x54 = 0x0110,
 *   poll IRQ status 0x126 for bit 0x08, clear, read frame from the 0xAAAA FIFO
 *   (in 4 KiB chunks) and verify CRC-32/MPEG-2.
 *
 * The sensor is too small for NBIS minutiae matching, so matching is done by
 * gm-match.c (ORB-like keypoints + RANSAC).
 *
 * Copyright (C) 2026 enBeg
 * Developed with the assistance of Claude (Anthropic), see README.md.
 * Chip ID 0x2208xx / UX370UAR support added by filippobrundia (assisted by Antigravity).
 *
 * This library is free software; you can redistribute it and/or
 * modify it under the terms of the GNU Lesser General Public
 * License as published by the Free Software Foundation; either
 * version 2.1 of the License, or (at your option) any later version.
 */

#define FP_COMPONENT "goodixmilan"

#include "drivers_api.h"
#include "gm-match.h"

#include <errno.h>
#include <linux/gpio.h>
#include <linux/spi/spidev.h>
#include <sys/ioctl.h>
#include <fcntl.h>
#include <math.h>
#include <unistd.h>

#define GM_FIFO_CHUNK      4092           /* fits spidev default bufsiz */

#define GM_GPIO_LABEL      "INT344B"
#define GM_GPIO_RESET_LINE 130            /* GPP_F10 from UX370UAR ACPI _CRS */

#define GM_REG_IRQ_CLEAR   0x0124
#define GM_REG_IRQ_STATUS  0x0126
#define GM_IRQ_IMAGE       0x0008

/* Finger presence thresholds:
 *   0x2202xx uses gm_ridge_energy(); 0x2208xx uses background MAD diff_quality(). */
#define GM_RIDGE_PRESENT   40.0f
#define GM_RIDGE_ABSENT    35.0f
#define GM_DIFF_ABSENT     30.0f
#define GM_DIFF_PRESENT    70.0f

#define GM_MATCH_THRESHOLD 12
#define GM_ENROLL_STAGES   12

typedef enum {
  GM_CHIP_2202,   /* Milan F, 108x88 */
  GM_CHIP_2208,   /* Milan Type 2, 176x54 */
} GmChipType;

typedef struct
{
  guint16    chip_id;
  GmChipType type;
  int        w;
  int        h;
  gsize      rawlen;
  float      quality_min;
  guint      settle_us;
} GmChipProfile;

static const GmChipProfile gm_profiles[] = {
  { 0x2202, GM_CHIP_2202, 108, 88, 0x37B4, 300.0f, 250000 },
  { 0x2208, GM_CHIP_2208, 176, 54, 0x4624,  80.0f, 200000 },
};

static const guint16 gm_mode_capture_2202[][2] = {
  { 0x005C, 0x0080 }, { 0x0120, 0x0408 }, { 0x0052, 0x0008 }, { 0x0050, 0x0501 },
};

static const guint16 gm_mode2_init_2208[][2] = {
  { 0x00BA, 0x8001 }, { 0x00CA, 0x0000 },
  { 0x0084, 0xC6C8 }, { 0x0086, 0xC6CE }, { 0x0088, 0xC7BF }, { 0x008A, 0xCFC3 },
  { 0x008C, 0xC8C8 }, { 0x008E, 0xC9C9 }, { 0x0090, 0xBFBF }, { 0x0092, 0xC2C2 },
  { 0x0094, 0xC000 }, { 0x0096, 0xC200 }, { 0x0098, 0x0000 }, { 0x009A, 0x0000 },
  { 0x00D2, 0x0000 }, { 0x00D4, 0x0000 }, { 0x00D6, 0x0000 }, { 0x00D8, 0x0000 },
  { 0x0050, 0x0501 }, { 0x00D0, 0x0000 }, { 0x0070, 0x0000 },
  { 0x0072, 0x0000 }, { 0x0074, 0x0000 },
  { 0x0026, 0x1200 }, { 0x0012, 0x0403 }, { 0x0020, 0x4010 },
};

static const guint16 gm_mode5_capture_2208[][2] = {
  { 0x012A, 0x0008 }, { 0x0052, 0x0008 }, { 0x0054, 0x0100 },
  { 0x0066, 0x0200 }, { 0x007C, 0x4401 }, { 0x0228, 0x0000 },
  { 0x0070, 0x0000 }, { 0x0072, 0x0000 }, { 0x0074, 0x0000 },
};

struct _FpiDeviceGoodixMilan
{
  FpDevice             parent;

  int                  fd;
  const GmChipProfile *profile;
  guint16              reg5c;
  float               *bg;            /* empty sensor frame, w x h */
  GPtrArray           *enroll_imgs;   /* GBytes, prepared (w-4) x (h-4) */
};

G_DECLARE_FINAL_TYPE (FpiDeviceGoodixMilan, fpi_device_goodixmilan, FPI, DEVICE_GOODIXMILAN, FpDevice);
G_DEFINE_TYPE (FpiDeviceGoodixMilan, fpi_device_goodixmilan, FP_TYPE_DEVICE);

static inline int gm_w (const FpiDeviceGoodixMilan *self) { return self->profile->w; }
static inline int gm_h (const FpiDeviceGoodixMilan *self) { return self->profile->h; }
static inline int gm_pixels (const FpiDeviceGoodixMilan *self) { return self->profile->w * self->profile->h; }
static inline int gm_prep_w (const FpiDeviceGoodixMilan *self) { return self->profile->w - 4; }
static inline int gm_prep_h (const FpiDeviceGoodixMilan *self) { return self->profile->h - 4; }
static inline gsize gm_prep_size (const FpiDeviceGoodixMilan *self)
{
  return (gsize) gm_prep_w (self) * (gsize) gm_prep_h (self);
}

/* ======================================================================== SPI */

static gboolean
gm_xfer (FpiDeviceGoodixMilan *self, const guint8 *wr, gsize wlen,
         guint8 *rd, gsize rlen, GError **error)
{
  /* All sensor I/O happens in a worker thread, so the spidev ioctl is issued
   * directly (fpi_spi_transfer_submit_sync() would spawn yet another thread).
   * Write and read share one message so that CS stays asserted in between. */
  struct spi_ioc_transfer x[2] = {
    { .tx_buf = (guintptr) wr, .len = wlen, .bits_per_word = 8 },
    { .rx_buf = (guintptr) rd, .len = rlen, .bits_per_word = 8 },
  };

  if (ioctl (self->fd, SPI_IOC_MESSAGE (rlen ? 2 : 1), x) < 0)
    {
      int e = errno;
      g_set_error (error, G_IO_ERROR, g_io_error_from_errno (e), "SPI transfer failed: %s", g_strerror (e));
      return FALSE;
    }
  return TRUE;
}

static gboolean
gm_cmd (FpiDeviceGoodixMilan *self, guint8 c, GError **error)
{
  return gm_xfer (self, &c, 1, NULL, 0, error);
}

static gboolean
gm_set_addr (FpiDeviceGoodixMilan *self, guint16 addr, GError **error)
{
  guint8 b[3] = { 0xF0, addr >> 8, addr & 0xFF };

  return gm_xfer (self, b, 3, NULL, 0, error);
}

static gboolean
gm_read (FpiDeviceGoodixMilan *self, guint16 addr, guint8 *buf, gsize n, GError **error)
{
  const guint8 f1 = 0xF1;

  return gm_set_addr (self, addr, error) && gm_xfer (self, &f1, 1, buf, n, error);
}

static gboolean
gm_read16 (FpiDeviceGoodixMilan *self, guint16 addr, guint16 *val, GError **error)
{
  guint8 b[2];

  if (!gm_read (self, addr, b, 2, error))
    return FALSE;
  *val = b[0] << 8 | b[1];
  return TRUE;
}

static gboolean
gm_write16 (FpiDeviceGoodixMilan *self, guint16 addr, guint16 val, GError **error)
{
  guint8 b[7] = { 0xF0, addr >> 8, addr & 0xFF, 0x00, 0x01, val >> 8, val & 0xFF };

  return gm_xfer (self, b, 7, NULL, 0, error);
}

static gboolean
gm_read_chip_id (FpiDeviceGoodixMilan *self, guint32 *id, GError **error)
{
  guint8 b[4];

  if (!gm_read (self, 0x0000, b, 4, error))
    return FALSE;
  *id = (guint32) b[2] << 24 | (guint32) b[3] << 16 | b[0] << 8 | b[1];
  return TRUE;
}

static guint32
gm_crc32_mpeg2 (const guint8 *d, gsize n)
{
  guint32 c = 0xFFFFFFFF;

  for (gsize i = 0; i < n; i++)
    {
      c ^= (guint32) d[i] << 24;
      for (int k = 0; k < 8; k++)
        c = c & 0x80000000 ? (c << 1) ^ 0x04C11DB7 : c << 1;
    }
  return c;
}

/* Capture one raw frame. Runs in a worker thread. Returns w x h floats. */
static float *
gm_capture_frame_once (FpiDeviceGoodixMilan *self, GError **error)
{
  const gsize rawlen = self->profile->rawlen;
  const int w = gm_w (self), h = gm_h (self);
  const gboolean is_2208 = self->profile->type == GM_CHIP_2208;
  g_autofree guint8 *raw = g_malloc (rawlen);
  const guint8 f1 = 0xF1;
  guint16 st = 0, seed_hi, seed_lo;
  gint64 t0;
  guint32 crc;
  float *frame;

  if (!gm_cmd (self, 0xC0, error))
    return NULL;
  g_usleep (is_2208 ? 2000 : 1000);
  if (!gm_read16 (self, GM_REG_IRQ_STATUS, &st, error))
    return NULL;
  if (st && !gm_write16 (self, GM_REG_IRQ_CLEAR, st, error))
    return NULL;
  if (!gm_write16 (self, GM_REG_IRQ_CLEAR, 0x00FF, error))
    return NULL;
  if (is_2208)
    {
      if (!gm_write16 (self, 0x005C, self->reg5c ? self->reg5c : 0x0080, error))
        return NULL;
      for (guint i = 0; i < G_N_ELEMENTS (gm_mode5_capture_2208); i++)
        if (!gm_write16 (self, gm_mode5_capture_2208[i][0], gm_mode5_capture_2208[i][1], error))
          return NULL;
    }
  else
    {
      for (guint i = 0; i < G_N_ELEMENTS (gm_mode_capture_2202); i++)
        if (!gm_write16 (self, gm_mode_capture_2202[i][0], gm_mode_capture_2202[i][1], error))
          return NULL;
    }
  if (!gm_cmd (self, 0xC2, error))
    return NULL;
  g_usleep (is_2208 ? 2000 : 1000);
  if (!gm_write16 (self, 0x0054, 0x0110, error))
    return NULL;

  t0 = g_get_monotonic_time ();
  for (;;)
    {
      if (!gm_read16 (self, GM_REG_IRQ_STATUS, &st, error))
        return NULL;
      if (st & GM_IRQ_IMAGE)
        break;
      if (g_get_monotonic_time () - t0 > G_USEC_PER_SEC)
        {
          gm_cmd (self, 0xC0, NULL);
          g_set_error (error, FP_DEVICE_ERROR, FP_DEVICE_ERROR_PROTO,
                       "Image capture timed out (status 0x%04x)", st);
          return NULL;
        }
      g_usleep (2000);
    }
  if (!gm_write16 (self, GM_REG_IRQ_CLEAR, st, error))
    return NULL;

  /* the 0xAAAA FIFO can be drained in chunks after a single address write */
  if (!gm_set_addr (self, 0xAAAA, error))
    return NULL;
  for (gsize off = 0; off < rawlen; off += GM_FIFO_CHUNK)
    if (!gm_xfer (self, &f1, 1, raw + off, MIN (GM_FIFO_CHUNK, rawlen - off), error))
      return NULL;

  if (!gm_read16 (self, 0x0074, &seed_hi, error) || !gm_read16 (self, 0x0072, &seed_lo, error))
    return NULL;
  gm_cmd (self, 0xC0, NULL);

  crc = gm_crc32_mpeg2 (raw, rawlen - 4);
  if (raw[rawlen - 4] != ((crc >> 8) & 0xFF) || raw[rawlen - 3] != (crc & 0xFF) ||
      raw[rawlen - 2] != (crc >> 24) || raw[rawlen - 1] != ((crc >> 16) & 0xFF))
    {
      g_set_error (error, FP_DEVICE_ERROR, FP_DEVICE_ERROR_PROTO, "Frame CRC mismatch");
      return NULL;
    }
  if (seed_hi || seed_lo)
    {
      /* the Windows driver supports XOR-scrambled frames; never seen on this hardware */
      g_set_error (error, FP_DEVICE_ERROR, FP_DEVICE_ERROR_NOT_SUPPORTED,
                   "Scrambled image data (seed 0x%04x%04x) not supported", seed_hi, seed_lo);
      return NULL;
    }

  frame = g_new (float, w * h);
  if (is_2208)
    {
      /* 12-bit Milan Type 2 (0x2208) unpacking:
       * 176 raw rows x 102 bytes -> first 82 bytes -> 54 pixels/row (13x6B + 4B),
       * transposed into w (176) x h (54). */
      for (int r = 0; r < w; r++)
        {
          const guint8 *rb = raw + r * 102;
          int off = 0;
          for (int p = 0; p < h; p += 4)
            {
              if (p == h - 2)
                {
                  frame[(p + 0) * w + r] = rb[off + 1] + ((rb[off + 0] & 0x0F) << 8);
                  frame[(p + 1) * w + r] = (rb[off + 3] << 4) + (rb[off + 0] >> 4);
                  off += 4;
                }
              else
                {
                  frame[(p + 0) * w + r] = rb[off + 1] + ((rb[off + 0] & 0x0F) << 8);
                  frame[(p + 1) * w + r] = (rb[off + 3] << 4) + (rb[off + 0] >> 4);
                  frame[(p + 2) * w + r] = rb[off + 2] + ((rb[off + 5] & 0x0F) << 8);
                  frame[(p + 3) * w + r] = (rb[off + 4] << 4) + (rb[off + 5] >> 4);
                  off += 6;
                }
            }
        }
    }
  else
    {
      /* 12-bit Milan F (0x2202) unpacking: 6 bytes -> 4 pixels */
      for (int i = 0, p = 0; p < w * h; i += 6, p += 4)
        {
          const guint8 *b = raw + i;
          frame[p + 0] = b[1] + ((b[0] & 0x0F) << 8);
          frame[p + 1] = (b[3] << 4) + (b[0] >> 4);
          frame[p + 2] = b[2] + ((b[5] & 0x0F) << 8);
          frame[p + 3] = (b[4] << 4) + (b[5] >> 4);
        }
    }
  return frame;
}

static float *
gm_capture_frame (FpiDeviceGoodixMilan *self, GError **error)
{
  for (int attempt = 0;; attempt++)
    {
      g_autoptr(GError) local = NULL;
      float *f = gm_capture_frame_once (self, &local);

      if (f)
        return f;
      if (attempt == 2 || !g_error_matches (local, FP_DEVICE_ERROR, FP_DEVICE_ERROR_PROTO))
        {
          g_propagate_error (error, g_steal_pointer (&local));
          return NULL;
        }
      fp_dbg ("Retrying capture: %s", local->message);
      g_usleep (20000);
    }
}

/* ======================================================================== scanning (worker thread) */

typedef enum {
  SCAN_WAIT_LIFT,
  SCAN_WAIT_FINGER,
} ScanMode;

typedef struct
{
  ScanMode mode;
  float    quality;
  guint8  *prepared;           /* GM_PREP_SIZE, only for SCAN_WAIT_FINGER */
} ScanJob;

static void
scan_job_free (ScanJob *job)
{
  g_free (job->prepared);
  g_free (job);
}

static void
update_background (FpiDeviceGoodixMilan *self, const float *a, const float *b)
{
  const int npix = gm_pixels (self);

  if (!self->bg)
    {
      self->bg = g_new (float, npix);
      for (int i = 0; i < npix; i++)
        self->bg[i] = 0.5f * (a[i] + b[i]);
    }
  else
    {
      for (int i = 0; i < npix; i++)
        self->bg[i] = 0.7f * self->bg[i] + 0.15f * (a[i] + b[i]);
    }
}

static float
diff_quality (const float *bg, const float *f, int npix)
{
  double s = 0;

  for (int i = 0; i < npix; i++)
    s += fabsf (bg[i] - f[i]);
  return (float) (s / npix);
}

static void
scan_thread (GTask *task, gpointer source, gpointer task_data, GCancellable *cancellable)
{
  FpiDeviceGoodixMilan *self = source;
  ScanJob *job = task_data;
  const int w = gm_w (self), h = gm_h (self), npix = gm_pixels (self);
  const gboolean is_2208 = self->profile->type == GM_CHIP_2208;
  g_autofree float *prev_empty = NULL;
  int hits = 0, calm = 0;
  GError *error = NULL;

  while (!g_cancellable_set_error_if_cancelled (cancellable, &error))
    {
      g_autofree float *f = gm_capture_frame (self, &error);
      gboolean absent, present;

      if (!f)
        break;

      if (is_2208)
        {
          if (!self->bg)
            {
              if (prev_empty && diff_quality (prev_empty, f, npix) < 25.0f)
                update_background (self, prev_empty, f);
              g_free (prev_empty);
              prev_empty = g_steal_pointer (&f);
              g_usleep (30000);
              continue;
            }
          float q = diff_quality (self->bg, f, npix);
          absent = q < GM_DIFF_ABSENT;
          present = q > GM_DIFF_PRESENT;
        }
      else
        {
          float r = gm_ridge_energy (f, w, h);
          absent = r < GM_RIDGE_ABSENT;
          present = r > GM_RIDGE_PRESENT && self->bg != NULL;
        }

      if (absent)
        {
          hits = 0;
          if (prev_empty)
            update_background (self, prev_empty, f);
          g_free (prev_empty);
          prev_empty = g_steal_pointer (&f);
          if (job->mode == SCAN_WAIT_LIFT && ++calm >= 2)
            {
              g_task_return_boolean (task, TRUE);
              return;
            }
          g_usleep (50000);
          continue;
        }
      calm = 0;

      if (job->mode == SCAN_WAIT_FINGER && present && ++hits >= 2)
        {
          g_autofree float *best = NULL;
          g_autofree float *diff = g_new (float, npix);
          float best_q = -1;

          g_usleep (self->profile->settle_us);      /* let the finger settle */
          for (int k = 0; k < 2; k++)
            {
              g_autofree float *c = gm_capture_frame (self, &error);
              float cq;
              if (!c)
                {
                  g_task_return_error (task, error);
                  return;
                }
              cq = diff_quality (self->bg, c, npix);
              if (cq > best_q)
                {
                  best_q = cq;
                  g_free (best);
                  best = g_steal_pointer (&c);
                }
            }
          for (int i = 0; i < npix; i++)
            diff[i] = self->bg[i] - best[i];
          job->quality = best_q;
          job->prepared = g_malloc (gm_prep_size (self));
          gm_prepare (diff, w, h, job->prepared);
          fp_dbg ("Finger captured, quality %.1f", best_q);
          g_task_return_boolean (task, TRUE);
          return;
        }
      g_usleep (30000);
    }
  g_task_return_error (task, error);
}

static void
start_scan (FpiDeviceGoodixMilan *self, ScanMode mode, GAsyncReadyCallback cb)
{
  g_autoptr(GTask) task = g_task_new (self, fpi_device_get_cancellable (FP_DEVICE (self)), cb, NULL);
  ScanJob *job = g_new0 (ScanJob, 1);

  job->mode = mode;
  g_task_set_task_data (task, job, (GDestroyNotify) scan_job_free);
  if (mode == SCAN_WAIT_FINGER)
    fpi_device_report_finger_status (FP_DEVICE (self), FP_FINGER_STATUS_NEEDED);
  g_task_run_in_thread (task, scan_thread);
}

/* ======================================================================== print data
 *
 * fpi-data = (u algo, q w, q h, ay images, a(aqaqay) features)
 *   images:   the prepared GM_PREP_W x GM_PREP_H images, concatenated
 *   features: keypoints (x, y) and descriptors per image, valid only if
 *             algo == GM_ALGO_VERSION; otherwise recomputed from the images.
 */
#define GM_PRINT_FORMAT "(uqq@ay@a(aqaqay))"

static GVariant *
features_to_variant (const GmFeatures *f)
{
  g_autofree guint16 *x = g_new (guint16, MAX (f->n, 1));
  g_autofree guint16 *y = g_new (guint16, MAX (f->n, 1));

  for (int i = 0; i < f->n; i++)
    {
      x[i] = (guint16) f->x[i];
      y[i] = (guint16) f->y[i];
    }
  return g_variant_new ("(@aq@aq@ay)",
                        g_variant_new_fixed_array (G_VARIANT_TYPE_UINT16, x, f->n, sizeof (guint16)),
                        g_variant_new_fixed_array (G_VARIANT_TYPE_UINT16, y, f->n, sizeof (guint16)),
                        g_variant_new_fixed_array (G_VARIANT_TYPE_BYTE, f->desc,
                                                   (gsize) f->n * GM_DESC_BYTES, 1));
}

static gboolean
variant_to_features (GVariant *v, GmFeatures *f)
{
  g_autoptr(GVariant) vx = NULL, vy = NULL, vd = NULL;
  const guint16 *x, *y;
  const guint8 *d;
  gsize nx, ny, nd;

  g_variant_get (v, "(@aq@aq@ay)", &vx, &vy, &vd);
  x = g_variant_get_fixed_array (vx, &nx, sizeof (guint16));
  y = g_variant_get_fixed_array (vy, &ny, sizeof (guint16));
  d = g_variant_get_fixed_array (vd, &nd, 1);
  if (nx != ny || nd != nx * GM_DESC_BYTES)
    return FALSE;
  f->n = nx;
  f->x = malloc (sizeof (float) * MAX (nx, 1));
  f->y = malloc (sizeof (float) * MAX (nx, 1));
  f->desc = malloc (MAX (nd, 1));
  for (gsize i = 0; i < nx; i++)
    {
      f->x[i] = x[i];
      f->y[i] = y[i];
    }
  memcpy (f->desc, d, nd);
  return TRUE;
}

/* Builds the print data, extracting the features (slow: call from a worker thread). */
static GVariant *
build_print_data (GPtrArray *imgs, int prep_w, int prep_h)
{
  g_autoptr(GByteArray) all = g_byte_array_new ();
  GVariantBuilder feats;

  g_variant_builder_init (&feats, G_VARIANT_TYPE ("a(aqaqay)"));
  for (guint i = 0; i < imgs->len; i++)
    {
      gsize n;
      const guint8 *d = g_bytes_get_data (g_ptr_array_index (imgs, i), &n);
      GmFeatures f;

      g_byte_array_append (all, d, n);
      gm_extract (d, prep_w, prep_h, &f);
      g_variant_builder_add_value (&feats, features_to_variant (&f));
      gm_features_clear (&f);
    }
  return g_variant_new (GM_PRINT_FORMAT, (guint32) GM_ALGO_VERSION,
                        (guint16) prep_w, (guint16) prep_h,
                        g_variant_new_fixed_array (G_VARIANT_TYPE_BYTE, all->data, all->len, 1),
                        g_variant_builder_end (&feats));
}

typedef struct
{
  GVariant     *holder;
  GVariant     *images;
  GVariant     *features;       /* NULL if stale */
  const guint8 *img_data;
  gsize         n;
} PrintData;

static void
print_data_clear (PrintData *pd)
{
  g_clear_pointer (&pd->features, g_variant_unref);
  g_clear_pointer (&pd->images, g_variant_unref);
  g_clear_pointer (&pd->holder, g_variant_unref);
}

static gboolean
print_data_load (FpPrint *print, int prep_w, int prep_h, PrintData *pd)
{
  guint32 algo;
  guint16 w, h;
  gsize len;
  const gsize prep_size = (gsize) prep_w * (gsize) prep_h;

  memset (pd, 0, sizeof (*pd));
  g_object_get (print, "fpi-data", &pd->holder, NULL);
  if (!pd->holder || !g_variant_check_format_string (pd->holder, GM_PRINT_FORMAT, FALSE))
    return FALSE;
  g_variant_get (pd->holder, GM_PRINT_FORMAT, &algo, &w, &h, &pd->images, &pd->features);
  if (w != prep_w || h != prep_h)
    return FALSE;
  pd->img_data = g_variant_get_fixed_array (pd->images, &len, 1);
  pd->n = len / prep_size;
  if (algo != GM_ALGO_VERSION || g_variant_n_children (pd->features) != pd->n)
    g_clear_pointer (&pd->features, g_variant_unref);
  return TRUE;
}

static void
print_data_features (PrintData *pd, int prep_w, int prep_h, gsize i, GmFeatures *f)
{
  const gsize prep_size = (gsize) prep_w * (gsize) prep_h;

  if (pd->features)
    {
      g_autoptr(GVariant) v = g_variant_get_child_value (pd->features, i);
      if (variant_to_features (v, f))
        return;
    }
  gm_extract (pd->img_data + i * prep_size, prep_w, prep_h, f);
}

/* ======================================================================== matching (worker thread) */

typedef struct
{
  guint8    *probe;            /* prep_w * prep_h */
  GPtrArray *prints;           /* FpPrint, candidates */
  gint       best_index;
  gint       best_score;
} MatchJob;

static void
match_job_free (MatchJob *job)
{
  g_free (job->probe);
  g_ptr_array_unref (job->prints);
  g_free (job);
}

static void
match_thread (GTask *task, gpointer source, gpointer task_data, GCancellable *cancellable)
{
  FpiDeviceGoodixMilan *self = source;
  MatchJob *job = task_data;
  const int prep_w = gm_prep_w (self), prep_h = gm_prep_h (self);
  GmFeatures probe;
  gint64 t0 = g_get_monotonic_time ();

  gm_extract (job->probe, prep_w, prep_h, &probe);
  job->best_index = -1;
  job->best_score = 0;

  for (guint p = 0; p < job->prints->len && !g_cancellable_is_cancelled (cancellable); p++)
    {
      PrintData pd;

      if (!print_data_load (g_ptr_array_index (job->prints, p), prep_w, prep_h, &pd))
        {
          fp_warn ("Ignoring print %u with unknown data format", p);
          print_data_clear (&pd);
          continue;
        }
      for (gsize i = 0; i < pd.n; i++)
        {
          GmFeatures t;
          int s;

          print_data_features (&pd, prep_w, prep_h, i, &t);
          s = gm_match (&probe, &t);
          gm_features_clear (&t);
          if (s > job->best_score)
            {
              job->best_score = s;
              job->best_index = p;
            }
        }
      print_data_clear (&pd);
    }
  gm_features_clear (&probe);
  fp_dbg ("Best match score %d (threshold %d), %" G_GINT64_FORMAT " ms",
          job->best_score, GM_MATCH_THRESHOLD, (g_get_monotonic_time () - t0) / 1000);
  g_task_return_boolean (task, TRUE);
}

/* ======================================================================== enroll */

static void enroll_lift_done (GObject *src, GAsyncResult *res, gpointer user_data);

static void
enroll_finalize_thread (GTask *task, gpointer source, gpointer task_data, GCancellable *cancellable)
{
  FpiDeviceGoodixMilan *self = source;

  g_task_return_pointer (task,
                         g_variant_ref_sink (build_print_data (task_data, gm_prep_w (self), gm_prep_h (self))),
                         (GDestroyNotify) g_variant_unref);
}

static void
enroll_finalize_done (GObject *src, GAsyncResult *res, gpointer user_data)
{
  FpDevice *dev = FP_DEVICE (src);
  g_autoptr(GVariant) data = g_task_propagate_pointer (G_TASK (res), NULL);
  FpPrint *print = NULL;

  fpi_device_get_enroll_data (dev, &print);
  fpi_print_set_type (print, FPI_PRINT_RAW);
  fpi_print_set_device_stored (print, FALSE);
  g_object_set (print, "fpi-data", data, NULL);
  fpi_device_report_finger_status (dev, FP_FINGER_STATUS_NONE);
  fpi_device_enroll_complete (dev, g_object_ref (print), NULL);
}

static void
enroll_finger_done (GObject *src, GAsyncResult *res, gpointer user_data)
{
  FpiDeviceGoodixMilan *self = FPI_DEVICE_GOODIXMILAN (src);
  FpDevice *dev = FP_DEVICE (self);
  ScanJob *job = g_task_get_task_data (G_TASK (res));
  GError *error = NULL;

  if (!g_task_propagate_boolean (G_TASK (res), &error))
    {
      fpi_device_enroll_complete (dev, NULL, error);
      return;
    }
  fpi_device_report_finger_status (dev, FP_FINGER_STATUS_PRESENT);

  if (job->quality < self->profile->quality_min)
    {
      fpi_device_enroll_progress (dev, self->enroll_imgs->len, NULL,
                                  fpi_device_retry_new (FP_DEVICE_RETRY_CENTER_FINGER));
    }
  else
    {
      g_ptr_array_add (self->enroll_imgs, g_bytes_new (job->prepared, gm_prep_size (self)));
      fpi_device_enroll_progress (dev, self->enroll_imgs->len, NULL, NULL);
    }

  if (self->enroll_imgs->len >= GM_ENROLL_STAGES)
    {
      g_autoptr(GTask) task = g_task_new (self, NULL, enroll_finalize_done, NULL);

      g_task_set_task_data (task, g_steal_pointer (&self->enroll_imgs), (GDestroyNotify) g_ptr_array_unref);
      g_task_run_in_thread (task, enroll_finalize_thread);
      return;
    }
  start_scan (self, SCAN_WAIT_LIFT, enroll_lift_done);
}

static void
enroll_lift_done (GObject *src, GAsyncResult *res, gpointer user_data)
{
  FpiDeviceGoodixMilan *self = FPI_DEVICE_GOODIXMILAN (src);
  GError *error = NULL;

  if (!g_task_propagate_boolean (G_TASK (res), &error))
    {
      g_clear_pointer (&self->enroll_imgs, g_ptr_array_unref);
      fpi_device_enroll_complete (FP_DEVICE (self), NULL, error);
      return;
    }
  fpi_device_report_finger_status (FP_DEVICE (self), FP_FINGER_STATUS_NONE);
  start_scan (self, SCAN_WAIT_FINGER, enroll_finger_done);
}

static void
gm_enroll (FpDevice *dev)
{
  FpiDeviceGoodixMilan *self = FPI_DEVICE_GOODIXMILAN (dev);

  g_clear_pointer (&self->enroll_imgs, g_ptr_array_unref);
  self->enroll_imgs = g_ptr_array_new_with_free_func ((GDestroyNotify) g_bytes_unref);
  start_scan (self, SCAN_WAIT_LIFT, enroll_lift_done);
}

/* ======================================================================== verify / identify */

static void
complete_match_action (FpDevice *dev, GError *error)
{
  if (fpi_device_get_current_action (dev) == FPI_DEVICE_ACTION_VERIFY)
    fpi_device_verify_complete (dev, error);
  else
    fpi_device_identify_complete (dev, error);
}

static void
match_done (GObject *src, GAsyncResult *res, gpointer user_data)
{
  FpDevice *dev = FP_DEVICE (src);
  MatchJob *job = g_task_get_task_data (G_TASK (res));
  GError *error = NULL;
  gboolean ok;

  if (!g_task_propagate_boolean (G_TASK (res), &error))
    {
      complete_match_action (dev, error);
      return;
    }
  ok = job->best_score >= GM_MATCH_THRESHOLD;

  if (fpi_device_get_current_action (dev) == FPI_DEVICE_ACTION_VERIFY)
    fpi_device_verify_report (dev, ok ? FPI_MATCH_SUCCESS : FPI_MATCH_FAIL, NULL, NULL);
  else
    fpi_device_identify_report (dev, ok ? g_ptr_array_index (job->prints, job->best_index) : NULL,
                                NULL, NULL);
  complete_match_action (dev, NULL);
}

static void
match_finger_done (GObject *src, GAsyncResult *res, gpointer user_data)
{
  FpiDeviceGoodixMilan *self = FPI_DEVICE_GOODIXMILAN (src);
  FpDevice *dev = FP_DEVICE (self);
  ScanJob *scan = g_task_get_task_data (G_TASK (res));
  g_autoptr(GTask) task = NULL;
  GError *error = NULL;
  MatchJob *job;

  if (!g_task_propagate_boolean (G_TASK (res), &error))
    {
      complete_match_action (dev, error);
      return;
    }
  fpi_device_report_finger_status (dev, FP_FINGER_STATUS_PRESENT);

  if (scan->quality < self->profile->quality_min)
    {
      error = fpi_device_retry_new (FP_DEVICE_RETRY_CENTER_FINGER);
      if (fpi_device_get_current_action (dev) == FPI_DEVICE_ACTION_VERIFY)
        fpi_device_verify_report (dev, FPI_MATCH_ERROR, NULL, error);
      else
        fpi_device_identify_report (dev, NULL, NULL, error);
      complete_match_action (dev, NULL);
      return;
    }

  job = g_new0 (MatchJob, 1);
  job->probe = g_steal_pointer (&scan->prepared);
  if (fpi_device_get_current_action (dev) == FPI_DEVICE_ACTION_VERIFY)
    {
      FpPrint *print = NULL;
      fpi_device_get_verify_data (dev, &print);
      job->prints = g_ptr_array_new_with_free_func (g_object_unref);
      g_ptr_array_add (job->prints, g_object_ref (print));
    }
  else
    {
      GPtrArray *gallery = NULL;
      fpi_device_get_identify_data (dev, &gallery);
      job->prints = g_ptr_array_ref (gallery);
    }

  task = g_task_new (self, fpi_device_get_cancellable (dev), match_done, NULL);
  g_task_set_task_data (task, job, (GDestroyNotify) match_job_free);
  g_task_run_in_thread (task, match_thread);
}

static void
match_lift_done (GObject *src, GAsyncResult *res, gpointer user_data)
{
  FpiDeviceGoodixMilan *self = FPI_DEVICE_GOODIXMILAN (src);
  GError *error = NULL;

  if (!g_task_propagate_boolean (G_TASK (res), &error))
    {
      complete_match_action (FP_DEVICE (self), error);
      return;
    }
  fpi_device_report_finger_status (FP_DEVICE (self), FP_FINGER_STATUS_NONE);
  start_scan (self, SCAN_WAIT_FINGER, match_finger_done);
}

static void
gm_verify_identify (FpDevice *dev)
{
  /* a finger still resting from a previous attempt must be lifted first */
  start_scan (FPI_DEVICE_GOODIXMILAN (dev), SCAN_WAIT_LIFT, match_lift_done);
}

/* ======================================================================== open / close */

static gboolean
gm_gpio_reset (void)
{
  int chip = -1;

  for (int n = 0; n < 8; n++)
    {
      struct gpiochip_info info = { 0 };
      g_autofree gchar *p = g_strdup_printf ("/dev/gpiochip%d", n);
      int fd = open (p, O_RDWR | O_CLOEXEC);
      if (fd < 0)
        continue;
      if (ioctl (fd, GPIO_GET_CHIPINFO_IOCTL, &info) == 0 &&
          g_str_has_prefix (info.label, GM_GPIO_LABEL) &&
          info.lines > GM_GPIO_RESET_LINE)
        {
          chip = fd;
          break;
        }
      close (fd);
    }
  if (chip < 0)
    chip = open ("/dev/gpiochip0", O_RDWR | O_CLOEXEC);
  if (chip < 0)
    {
      fp_warn ("Cannot open /dev/gpiochip* for reset: %s", g_strerror (errno));
      return FALSE;
    }

  struct gpio_v2_line_request req = { 0 };
  struct gpio_v2_line_values val = { 0 };
  req.num_lines = 1;
  req.offsets[0] = GM_GPIO_RESET_LINE;
  req.config.flags = GPIO_V2_LINE_FLAG_OUTPUT;
  g_strlcpy (req.consumer, "goodixmilan", sizeof (req.consumer));
  if (ioctl (chip, GPIO_V2_GET_LINE_IOCTL, &req) < 0 || req.fd < 0)
    {
      fp_warn ("Cannot claim reset GPIO line %d: %s", GM_GPIO_RESET_LINE, g_strerror (errno));
      close (chip);
      return FALSE;
    }

  val.mask = 1;
  val.bits = 0;
  ioctl (req.fd, GPIO_V2_LINE_SET_VALUES_IOCTL, &val);
  g_usleep (15000);
  val.bits = 1;
  ioctl (req.fd, GPIO_V2_LINE_SET_VALUES_IOCTL, &val);
  g_usleep (120000);

  close (req.fd);
  close (chip);
  return TRUE;
}

static void
gm_open (FpDevice *dev)
{
  FpiDeviceGoodixMilan *self = FPI_DEVICE_GOODIXMILAN (dev);
  const char *path = fpi_device_get_udev_data (dev, FPI_DEVICE_UDEV_SUBTYPE_SPIDEV);
  GError *error = NULL;
  guint32 id = 0;

  self->fd = open (path, O_RDWR | O_CLOEXEC);
  if (self->fd < 0)
    {
      fpi_device_open_complete (dev, g_error_new (G_IO_ERROR, g_io_error_from_errno (errno),
                                                  "Cannot open %s: %s", path, g_strerror (errno)));
      return;
    }
  if (!gm_read_chip_id (self, &id, &error))
    goto fail;

  /* Some laptops (e.g. ASUS UX370UAR) boot with the sensor reset GPIO held LOW,
   * causing chip ID reads to return 0x00000000 until pulsed HIGH. */
  gboolean did_reset = FALSE;
  if (id == 0x00000000 || id == 0xFFFFFFFF)
    {
      fp_dbg ("Chip ID 0x%08x; pulsing hardware reset GPIO", id);
      did_reset = gm_gpio_reset ();
      if (did_reset && !gm_read_chip_id (self, &id, &error))
        goto fail;
    }

  self->profile = NULL;
  for (guint i = 0; i < G_N_ELEMENTS (gm_profiles); i++)
    {
      if ((id >> 8) == gm_profiles[i].chip_id)
        {
          self->profile = &gm_profiles[i];
          break;
        }
    }
  fp_dbg ("Chip ID 0x%08x", id);
  if (!self->profile)
    {
      error = fpi_device_error_new_msg (FP_DEVICE_ERROR_NOT_SUPPORTED, "Unknown chip ID 0x%08x", id);
      goto fail;
    }

  if (self->profile->type == GM_CHIP_2208)
    {
      guint8 otp[32] = { 0 };
      gboolean otp_ok = TRUE;

      /* 0x2208 OTP read and mode2 init require a clean post-reset state */
      if (!did_reset)
        gm_gpio_reset ();

      /* Enable sequence after hardware reset */
      if (!gm_write16 (self, 0x0124, 0x0D00, &error) ||
          !gm_write16 (self, 0x0204, 0x0000, &error) ||
          !gm_cmd (self, 0xC0, &error))
        goto fail;
      g_usleep (15000);

      /* Read 32-byte factory calibration OTP for 0x005C */
      self->reg5c = 0x0080;
      for (guint i = 0; i < 32 && otp_ok; i++)
        {
          guint16 v = 0;
          otp_ok = gm_write16 (self, 0x0102, 0x0020, &error) &&
                   gm_write16 (self, 0x0104, i >> 2, &error) &&
                   gm_write16 (self, 0x0102, 0x0021, &error) &&
                   gm_write16 (self, 0x0102, 0x0020, &error) &&
                   gm_write16 (self, 0x0104, (i & 3) << 8, &error) &&
                   gm_write16 (self, 0x0102, 0x0022, &error) &&
                   gm_write16 (self, 0x0102, 0x0020, &error) &&
                   gm_read16 (self, 0x0106, &v, &error);
          otp[i] = v & 0xFF;
        }
      if (!otp_ok)
        goto fail;
      if (otp[0x16] != 0 && (guint8) (otp[0x16] + otp[0x17]) == 0xFF)
        self->reg5c = ((otp[0x16] >> 4) + 1) * 0x10;
      fp_dbg ("Goodix Milan 0x2208 OTP 0x005C = 0x%04x", self->reg5c);

      /* Write Milan Type 2 (0x2208) initialization registers */
      for (guint i = 0; i < G_N_ELEMENTS (gm_mode2_init_2208); i++)
        if (!gm_write16 (self, gm_mode2_init_2208[i][0], gm_mode2_init_2208[i][1], &error))
          goto fail;

      /* Warm up sensor with 2 discarded frames */
      for (int k = 0; k < 2; k++)
        {
          g_autofree float *warm = gm_capture_frame (self, &error);
          if (!warm)
            goto fail;
        }
    }
  else
    {
      if (!gm_cmd (self, 0xC0, &error))
        goto fail;
    }

  fpi_device_open_complete (dev, NULL);
  return;

fail:
  close (self->fd);
  self->fd = -1;
  self->profile = NULL;
  fpi_device_open_complete (dev, error);
}

static void
gm_close (FpDevice *dev)
{
  FpiDeviceGoodixMilan *self = FPI_DEVICE_GOODIXMILAN (dev);

  if (self->fd >= 0)
    {
      gm_cmd (self, 0xC0, NULL);
      close (self->fd);
      self->fd = -1;
    }
  self->profile = NULL;
  self->reg5c = 0;
  g_clear_pointer (&self->bg, g_free);
  g_clear_pointer (&self->enroll_imgs, g_ptr_array_unref);
  fpi_device_close_complete (dev, NULL);
}

/* ======================================================================== class */

static const FpIdEntry id_table[] = {
  { .udev_types = FPI_DEVICE_UDEV_SUBTYPE_SPIDEV, .spi_acpi_id = "GXFP3200" },
  { .udev_types = 0 }
};

static void
fpi_device_goodixmilan_init (FpiDeviceGoodixMilan *self)
{
  self->fd = -1;
}

static void
fpi_device_goodixmilan_class_init (FpiDeviceGoodixMilanClass *klass)
{
  FpDeviceClass *dev_class = FP_DEVICE_CLASS (klass);

  dev_class->id = "goodixmilan";
  dev_class->full_name = "Goodix Milan F SPI Fingerprint Sensor (GXFP3200)";
  dev_class->type = FP_DEVICE_TYPE_UDEV;
  dev_class->id_table = id_table;
  dev_class->scan_type = FP_SCAN_TYPE_PRESS;
  dev_class->nr_enroll_stages = GM_ENROLL_STAGES;
  dev_class->temp_hot_seconds = -1;

  dev_class->open = gm_open;
  dev_class->close = gm_close;
  dev_class->enroll = gm_enroll;
  dev_class->verify = gm_verify_identify;
  dev_class->identify = gm_verify_identify;

  fpi_device_class_auto_initialize_features (dev_class);
}

#ifdef GOODIXMILAN_TOD
/* entry point looked up by Ubuntu's libfprint TOD loader */
G_MODULE_EXPORT GType
fpi_tod_shared_driver_get_type (void)
{
  return fpi_device_goodixmilan_get_type ();
}
#endif
