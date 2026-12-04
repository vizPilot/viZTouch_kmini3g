/*
 * VizTouch - KMDF HID minidriver (mshidkmdf upper filter) for the Cypress TrueTouch Gen5 (cyttsp5) panel
 * of the Samsung Galaxy S5 Mini. I2C bit-banged on TLMM GPIO 18 (SDA) / 19 (SCL), INT on GPIO 17 (polled).
 *
 * Startup (same as Linux cyttsp5): the chip is in bootloader after power-on -> send BL_LAUNCH_APP,
 * re-read the HID descriptor, GET_SYSINFO for the panel resolution. Touch reports (id 0x01, 7-byte header,
 * 10-byte records) are translated to a standard Windows multi-touch digitizer HID report.
 *
 * UNTESTED / NOT COMPILED by the author.
 */
#include <ntddk.h>
#include <wdm.h>
#include <wdf.h>
#include <hidport.h>

#define VT_TAG        ((ULONG)'TZIV')
#define TLMM_PHYS     0xFD510000ULL
#define TLMM_SIZE     0x4000
#define GPIO_INT      17
#define TS_ADDR       0x24
#define HID_DESC_REG  0x0001
#define GPIO_CFG(n)   (0x1000 + (n) * 0x10)
#define GPIO_IO(n)    (0x1004 + (n) * 0x10)
#define CFG_OE        (1u << 9)
#define HALF_US       5
#define POLL_MS       8
#define MAX_REPORT    512
#define NFINGERS      5
#define OUT_LEN       (1 + NFINGERS * 7 + 1)
#define REPDESC_MAX   768

/* 0: operacion normal.  11: resumen de arranque en una pantalla azul 0x60FFXXXX (ver README). */
#define VT_DIAG       0
/* 1: pantalla azul 0x56SSXXXX en cada fallo de init (SS = paso, XXXX = NTSTATUS bajo). */
#define VT_FAILS      0
#if VT_FAILS
#define VT_FAIL(step, st) KeBugCheckEx(0x56000000 | (((ULONG)(step) & 0xFF) << 16) | ((ULONG)(st) & 0xFFFF), 0, 0, 0, 0)
#else
#define VT_FAIL(step, st) ((void)0)
#endif

typedef struct _DEV_CTX {
    volatile UCHAR *Tlmm;
    ULONG           Sda, Scl;
    WDFQUEUE        ReadQueue;
    WDFTIMER        Timer;
    USHORT          MaxX, MaxY, MaxP;
    USHORT          VendorId, ProductId, VersionId;
    USHORT          RepDescLen;
    UCHAR           RepDesc[REPDESC_MAX];
    UCHAR           InBuf[MAX_REPORT];
    UCHAR           PrevId[NFINGERS];
    USHORT          PrevX[NFINGERS], PrevY[NFINGERS];
    UCHAR           PrevP[NFINGERS];
    ULONG           PrevN;
} DEV_CTX, *PDEV_CTX;
WDF_DECLARE_CONTEXT_TYPE_WITH_NAME(DEV_CTX, GetDev)

/* ---------- GPIO / I2C bit-bang ---------- */
static __forceinline ULONG Rd(PDEV_CTX d, ULONG o) { return READ_REGISTER_ULONG((volatile ULONG *)(d->Tlmm + o)); }
static __forceinline VOID  Wr(PDEV_CTX d, ULONG o, ULONG v) { WRITE_REGISTER_ULONG((volatile ULONG *)(d->Tlmm + o), v); }
static VOID Drive(PDEV_CTX d, ULONG pin, BOOLEAN low)
{ ULONG c = Rd(d, GPIO_CFG(pin)); if (low) c |= CFG_OE; else c &= ~CFG_OE; Wr(d, GPIO_CFG(pin), c); }
static VOID Dly(void) { KeStallExecutionProcessor(HALF_US); }
static BOOLEAN SdaRd(PDEV_CTX d) { return (Rd(d, GPIO_IO(d->Sda)) & 1) != 0; }
static BOOLEAN SclHi(PDEV_CTX d)
{ ULONG i; Drive(d, d->Scl, FALSE);
  for (i = 0; i < 2000; i++) { if (Rd(d, GPIO_IO(d->Scl)) & 1) return TRUE; KeStallExecutionProcessor(5); }
  return FALSE; }
static VOID PinsInit(PDEV_CTX d)
{ ULONG p[3], i, c;
  p[0] = d->Sda; p[1] = d->Scl; p[2] = GPIO_INT;
  for (i = 0; i < 3; i++) {
    c = Rd(d, GPIO_CFG(p[i])); c &= ~((7u << 2) | 3u | CFG_OE);
    c |= 0x3;                                  /* pull-up */
    Wr(d, GPIO_CFG(p[i]), c);
    if (i < 2) Wr(d, GPIO_IO(p[i]), 0);
  } }
static BOOLEAN Start(PDEV_CTX d)
{ Drive(d, d->Sda, FALSE); Dly(); if (!SclHi(d)) return FALSE; Dly();
  Drive(d, d->Sda, TRUE); Dly(); Drive(d, d->Scl, TRUE); Dly(); return TRUE; }
static VOID Stop(PDEV_CTX d)
{ Drive(d, d->Sda, TRUE); Dly(); SclHi(d); Dly(); Drive(d, d->Sda, FALSE); Dly(); }
static BOOLEAN WByte(PDEV_CTX d, UCHAR b, BOOLEAN *ack)
{ int i;
  for (i = 7; i >= 0; i--) {
    Drive(d, d->Sda, (b & (1 << i)) ? FALSE : TRUE); Dly();
    if (!SclHi(d)) return FALSE; Dly(); Drive(d, d->Scl, TRUE);
  }
  Drive(d, d->Sda, FALSE); Dly(); if (!SclHi(d)) return FALSE; Dly();
  *ack = !SdaRd(d); Drive(d, d->Scl, TRUE); Dly(); return TRUE; }
static BOOLEAN RByte(PDEV_CTX d, UCHAR *b, BOOLEAN ack)
{ int i; UCHAR v = 0;
  Drive(d, d->Sda, FALSE);
  for (i = 0; i < 8; i++) {
    Dly(); if (!SclHi(d)) return FALSE; Dly();
    v = (UCHAR)((v << 1) | (SdaRd(d) ? 1 : 0)); Drive(d, d->Scl, TRUE);
  }
  Drive(d, d->Sda, ack ? TRUE : FALSE); Dly();
  if (!SclHi(d)) return FALSE; Dly(); Drive(d, d->Scl, TRUE); Dly(); Drive(d, d->Sda, FALSE);
  *b = v; return TRUE; }
static NTSTATUS Addr(PDEV_CTX d, BOOLEAN read)
{ BOOLEAN ack = FALSE;
  if (!Start(d)) return STATUS_IO_TIMEOUT;
  if (!WByte(d, (UCHAR)((TS_ADDR << 1) | (read ? 1 : 0)), &ack)) return STATUS_IO_TIMEOUT;
  return ack ? STATUS_SUCCESS : STATUS_NO_SUCH_DEVICE; }

/* write wlen bytes (STOP) and/or read rlen bytes (one transaction each; this chip does not take repeated start) */
static NTSTATUS Xfer(PDEV_CTX d, const UCHAR *w, ULONG wlen, UCHAR *r, ULONG rlen)
{ ULONG i; BOOLEAN ack; NTSTATUS st = STATUS_SUCCESS;
  if (wlen) {
    st = Addr(d, FALSE);
    for (i = 0; NT_SUCCESS(st) && i < wlen; i++) {
      if (!WByte(d, w[i], &ack)) st = STATUS_IO_TIMEOUT; else if (!ack) st = STATUS_DEVICE_PROTOCOL_ERROR;
    }
    Stop(d);
    if (!NT_SUCCESS(st)) return st;
  }
  if (rlen) {
    st = Addr(d, TRUE);
    for (i = 0; NT_SUCCESS(st) && i < rlen; i++)
      if (!RByte(d, &r[i], (BOOLEAN)(i + 1 < rlen))) st = STATUS_IO_TIMEOUT;
    Stop(d);
  }
  return st; }

static VOID SleepMs(ULONG ms) { LARGE_INTEGER t; t.QuadPart = -(LONGLONG)ms * 10000; KeDelayExecutionThread(KernelMode, FALSE, &t); }
static BOOLEAN IntLow(PDEV_CTX d) { return !(Rd(d, GPIO_IO(GPIO_INT)) & 1); }
static BOOLEAN WaitInt(PDEV_CTX d, ULONG ms) { ULONG i; for (i = 0; i < ms; i++) { if (IntLow(d)) return TRUE; SleepMs(1); } return IntLow(d); }

/* Lee un frame del chip: 2 bytes de longitud, y si hay datos, otra lectura con el frame completo. *outLen=0 => nada. */
static BOOLEAN ReadFrame(PDEV_CTX d, UCHAR *buf, ULONG max, ULONG *outLen)
{ UCHAR l[2]; ULONG len;
  *outLen = 0;
  if (!NT_SUCCESS(Xfer(d, NULL, 0, l, 2))) return FALSE;
  len = l[0] | (l[1] << 8);
  if (len <= 2) return TRUE;
  if (len > max) return FALSE;
  if (!NT_SUCCESS(Xfer(d, NULL, 0, buf, len))) return FALSE;
  *outLen = len; return TRUE; }

static VOID FlushPending(PDEV_CTX d)
{ UCHAR b[MAX_REPORT]; ULONG n, i;
  for (i = 0; i < 8 && IntLow(d); i++) { ReadFrame(d, b, MAX_REPORT, &n); SleepMs(2); } }

static NTSTATUS SendCmd(PDEV_CTX d, const UCHAR *frame, ULONG n)
{ UCHAR w[2 + 16];
  if (n > 12) return STATUS_INVALID_PARAMETER;
  w[0] = 0x04; w[1] = 0x00;                 /* output register 0x0004 (little endian) */
  RtlCopyMemory(w + 2, frame, n);
  return Xfer(d, w, 2 + n, NULL, 0); }

static USHORT CrcItuT(const UCHAR *p, ULONG n)   /* crc_itu_t(0xFFFF, p, n) */
{ USHORT crc = 0xFFFF; ULONG i, b;
  for (i = 0; i < n; i++) {
    crc ^= (USHORT)((USHORT)p[i] << 8);
    for (b = 0; b < 8; b++) crc = (crc & 0x8000) ? (USHORT)((crc << 1) ^ 0x1021) : (USHORT)(crc << 1);
  }
  return crc; }

static NTSTATUS ReadHidDesc(PDEV_CTX d, UCHAR *h)    /* h: 32 bytes. Escribe el registro, STOP, lee aparte */
{ ULONG t; NTSTATUS st = STATUS_DEVICE_DATA_ERROR; UCHAR w[2];
  w[0] = (UCHAR)HID_DESC_REG; w[1] = (UCHAR)(HID_DESC_REG >> 8);
  for (t = 0; t < 6; t++) {
    FlushPending(d);
    st = Xfer(d, w, 2, NULL, 0);
    if (NT_SUCCESS(st)) { SleepMs(2); st = Xfer(d, NULL, 0, h, 32); }
    if (NT_SUCCESS(st) && (h[0] | (h[1] << 8)) >= 30) return STATUS_SUCCESS;
    SleepMs(20);
  }
  return NT_SUCCESS(st) ? STATUS_DEVICE_DATA_ERROR : st; }

/* ---------- HID report descriptor (standard multitouch digitizer, 5 fingers, parallel mode) ---------- */
static VOID Put(PDEV_CTX d, ULONG *n, const UCHAR *p, ULONG k)
{ if (*n + k <= REPDESC_MAX) { RtlCopyMemory(d->RepDesc + *n, p, k); *n += k; } }

static VOID BuildRepDesc(PDEV_CTX d)
{
  static const UCHAR hdr[]  = { 0x05, 0x0D, 0x09, 0x04, 0xA1, 0x01, 0x85, 0x01 };
  static const UCHAR f_a[]  = { 0x09, 0x22, 0xA1, 0x02,
                                0x09, 0x42, 0x15, 0x00, 0x25, 0x01, 0x75, 0x01, 0x95, 0x01, 0x81, 0x02,
                                0x75, 0x07, 0x95, 0x01, 0x81, 0x03,
                                0x09, 0x51, 0x75, 0x08, 0x95, 0x01, 0x26, 0xFF, 0x00, 0x81, 0x02 };
  static const UCHAR xt[]   = { 0x05, 0x01, 0x09, 0x30, 0x75, 0x10, 0x95, 0x01, 0x26, 0, 0,
                                0x35, 0x00, 0x46, 0x30, 0x02, 0x65, 0x11, 0x55, 0x0E, 0x81, 0x02 };
  static const UCHAR yt[]   = { 0x09, 0x31, 0x75, 0x10, 0x95, 0x01, 0x26, 0, 0,
                                0x35, 0x00, 0x46, 0xE4, 0x03, 0x65, 0x11, 0x55, 0x0E, 0x81, 0x02 };
  static const UCHAR f_b[]  = { 0x05, 0x0D, 0x65, 0x00, 0x55, 0x00, 0x35, 0x00, 0x45, 0x00, 0x09, 0x30, 0x75, 0x08, 0x95, 0x01,
                                0x26, 0xFF, 0x00, 0x81, 0x02, 0xC0 };
  static const UCHAR tail[] = { 0x05, 0x0D, 0x09, 0x54, 0x15, 0x00, 0x25, 0x7F, 0x75, 0x08, 0x95, 0x01, 0x81, 0x02,
                                0x85, 0x02, 0x09, 0x55, 0x25, NFINGERS, 0x75, 0x08, 0x95, 0x01, 0xB1, 0x02, 0xC0 };
  UCHAR x[sizeof(xt)], y[sizeof(yt)]; ULONG n = 0, i;
  RtlCopyMemory(x, xt, sizeof(xt)); RtlCopyMemory(y, yt, sizeof(yt));
  x[9] = (UCHAR)d->MaxX; x[10] = (UCHAR)(d->MaxX >> 8);
  y[7] = (UCHAR)d->MaxY; y[8]  = (UCHAR)(d->MaxY >> 8);
  Put(d, &n, hdr, sizeof(hdr));
  for (i = 0; i < NFINGERS; i++) {
    Put(d, &n, f_a, sizeof(f_a)); Put(d, &n, x, sizeof(x)); Put(d, &n, y, sizeof(y)); Put(d, &n, f_b, sizeof(f_b));
  }
  Put(d, &n, tail, sizeof(tail));
  d->RepDescLen = (USHORT)n;
}

/* ---------- touch init ---------- */
static NTSTATUS TouchInit(PDEV_CTX d)
{
  UCHAR h[32], rb[MAX_REPORT], launch[11], sys[5]; ULONG len = 0, i, flags = 0, o; USHORT crc, hl, bl_desc_len; NTSTATUS st;
  RtlZeroMemory(h, sizeof(h));
  FlushPending(d);

  /* 1. el chip arranca en bootloader: lanzar la aplicacion (comando 0x3B del bootloader) */
  launch[0] = 0x0B; launch[1] = 0x00; launch[2] = 0x40; launch[3] = 0x00;
  launch[4] = 0x01; launch[5] = 0x3B; launch[6] = 0x00; launch[7] = 0x00;
  crc = CrcItuT(&launch[4], 4);
  launch[8] = (UCHAR)crc; launch[9] = (UCHAR)(crc >> 8); launch[10] = 0x17;
  st = SendCmd(d, launch, sizeof(launch));
  if (NT_SUCCESS(st)) {
    flags |= 0x01;                                              /* bit0: comando aceptado (ACK) */
    if (WaitInt(d, 300)) { flags |= 0x02; ReadFrame(d, rb, MAX_REPORT, &len); }   /* bit1: respuesta con INT */
  }
  SleepMs(300);                                                 /* arranque de la aplicacion */
  if (WaitInt(d, 300)) FlushPending(d);                         /* sentinel de reset */

  /* 2. descriptor HID (ahora de la aplicacion) */
  st = ReadHidDesc(d, h);
  if (NT_SUCCESS(st)) {
    flags |= 0x04;                                              /* bit2: descriptor leido */
    hl = h[0] | (h[1] << 8);
    o = (hl >= 32 && h[2] == 0xFF) ? 2 : 0;
    bl_desc_len = (USHORT)(h[6 + o] | (h[7 + o] << 8));
    if (bl_desc_len != 29) flags |= 0x08;                       /* bit3: report descriptor distinto del bootloader (29 bytes) */
    d->VendorId  = h[22 + o] | (h[23 + o] << 8);
    d->ProductId = h[24 + o] | (h[25 + o] << 8);
    d->VersionId = h[26 + o] | (h[27 + o] << 8);
  } else {
    d->VendorId = 0x04B4; d->ProductId = 0x0001; d->VersionId = 0x0001;
  }

  /* 3. GET_SYSINFO -> resolucion */
  d->MaxX = 719; d->MaxY = 1279; d->MaxP = 255;
  sys[0] = 0x05; sys[1] = 0x00; sys[2] = 0x2F; sys[3] = 0x00; sys[4] = 0x02;
  if (NT_SUCCESS(SendCmd(d, sys, sizeof(sys)))) {
    for (i = 0; i < 4; i++) {
      if (!WaitInt(d, 1000)) break;
      if (!ReadFrame(d, rb, MAX_REPORT, &len)) break;
      if (len >= 51 && rb[2] == 0x1F && (rb[4] & 0x7F) == 0x02) {
        USHORT rx = rb[39] | (rb[40] << 8), ry = rb[41] | (rb[42] << 8);
        flags |= 0x10;                                          /* bit4: sysinfo recibido */
        if (rx > 1 && ry > 1 && rx < 0x7FFF && ry < 0x7FFF) { d->MaxX = rx - 1; d->MaxY = ry - 1; flags |= 0x20; }  /* bit5: resolucion valida */
        break;
      }
    }
  }

  BuildRepDesc(d);
  d->PrevN = 0;

#if VT_DIAG == 11
  KeBugCheckEx(0x60000000 | ((flags & 0xFF) << 16) | d->MaxX, 0, 0, 0, 0);
#endif
  UNREFERENCED_PARAMETER(flags);
  return STATUS_SUCCESS;
}

/* ---------- polling / translation ---------- */
static VOID EvtTimer(WDFTIMER Timer)
{
  WDFDEVICE dev = (WDFDEVICE)WdfTimerGetParentObject(Timer);
  PDEV_CTX d = GetDev(dev);
  ULONG len, cnt, i, j, k = 0; WDFREQUEST req; PVOID out; size_t outLen; UCHAR rep[OUT_LEN];
  UCHAR curId[NFINGERS]; USHORT curX[NFINGERS], curY[NFINGERS]; UCHAR curP[NFINGERS]; ULONG curN = 0;

  if (!IntLow(d)) return;
  if (!ReadFrame(d, d->InBuf, MAX_REPORT, &len) || len < 7) return;
  if (d->InBuf[2] != 0x01) return;                       /* solo reporte de toque */

  cnt = d->InBuf[5] & 0x1F;
  if (cnt > NFINGERS) cnt = NFINGERS;
  if (7 + cnt * 10 > len) cnt = (len - 7) / 10;

  RtlZeroMemory(rep, sizeof(rep));
  rep[0] = 0x01;
  for (i = 0; i < cnt; i++) {
    UCHAR *r = d->InBuf + 7 + i * 10; UCHAR *s = rep + 1 + k * 7;
    curId[curN] = (UCHAR)(r[1] & 0x1F);
    curX[curN] = (USHORT)(r[2] | (r[3] << 8)); curY[curN] = (USHORT)(r[4] | (r[5] << 8)); curP[curN] = r[6];
    s[0] = 1; s[1] = curId[curN];
    s[2] = (UCHAR)curX[curN]; s[3] = (UCHAR)(curX[curN] >> 8);
    s[4] = (UCHAR)curY[curN]; s[5] = (UCHAR)(curY[curN] >> 8);
    s[6] = curP[curN];
    curN++; k++;
  }
  for (j = 0; j < d->PrevN && k < NFINGERS; j++) {       /* dedos que se levantaron: tip = 0 */
    BOOLEAN still = FALSE;
    for (i = 0; i < curN; i++) if (curId[i] == d->PrevId[j]) still = TRUE;
    if (!still) {
      UCHAR *s = rep + 1 + k * 7;
      s[0] = 0; s[1] = d->PrevId[j];
      s[2] = (UCHAR)d->PrevX[j]; s[3] = (UCHAR)(d->PrevX[j] >> 8);
      s[4] = (UCHAR)d->PrevY[j]; s[5] = (UCHAR)(d->PrevY[j] >> 8);
      s[6] = 0; k++;
    }
  }
  rep[1 + NFINGERS * 7] = (UCHAR)k;
  for (i = 0; i < curN; i++) { d->PrevId[i] = curId[i]; d->PrevX[i] = curX[i]; d->PrevY[i] = curY[i]; d->PrevP[i] = curP[i]; }
  d->PrevN = curN;

  if (!NT_SUCCESS(WdfIoQueueRetrieveNextRequest(d->ReadQueue, &req))) return;
  if (!NT_SUCCESS(WdfRequestRetrieveOutputBuffer(req, 1, &out, &outLen))) { WdfRequestComplete(req, STATUS_BUFFER_TOO_SMALL); return; }
  if (outLen > sizeof(rep)) outLen = sizeof(rep);
  RtlCopyMemory(out, rep, outLen);
  WdfRequestSetInformation(req, outLen);
  WdfRequestComplete(req, STATUS_SUCCESS);
}

/* ---------- HID IOCTLs ---------- */
static VOID CopyOut(WDFREQUEST r, PVOID src, size_t n)
{ PVOID out; size_t ol; NTSTATUS st = WdfRequestRetrieveOutputBuffer(r, n, &out, &ol);
  if (NT_SUCCESS(st)) { RtlCopyMemory(out, src, n); WdfRequestSetInformation(r, n); }
  WdfRequestComplete(r, st); }

static VOID EvtIoInternal(WDFQUEUE Q, WDFREQUEST R, size_t OL, size_t IL, ULONG Code)
{
  PDEV_CTX d = GetDev(WdfIoQueueGetDevice(Q));
  UNREFERENCED_PARAMETER(OL); UNREFERENCED_PARAMETER(IL);
  switch (Code) {
  case IOCTL_HID_GET_DEVICE_DESCRIPTOR: {
    HID_DESCRIPTOR hd; RtlZeroMemory(&hd, sizeof(hd));
    hd.bLength = sizeof(HID_DESCRIPTOR); hd.bDescriptorType = HID_HID_DESCRIPTOR_TYPE;
    hd.bcdHID = 0x0100; hd.bCountry = 0; hd.bNumDescriptors = 1;
    hd.DescriptorList[0].bReportType = HID_REPORT_DESCRIPTOR_TYPE;
    hd.DescriptorList[0].wReportLength = d->RepDescLen;
    CopyOut(R, &hd, sizeof(hd)); return; }
  case IOCTL_HID_GET_REPORT_DESCRIPTOR:
    CopyOut(R, d->RepDesc, d->RepDescLen); return;
  case IOCTL_HID_GET_DEVICE_ATTRIBUTES: {
    HID_DEVICE_ATTRIBUTES a; RtlZeroMemory(&a, sizeof(a));
    a.Size = sizeof(a); a.VendorID = d->VendorId; a.ProductID = d->ProductId; a.VersionNumber = d->VersionId;
    CopyOut(R, &a, sizeof(a)); return; }
  case IOCTL_HID_READ_REPORT: {
    NTSTATUS st = WdfRequestForwardToIoQueue(R, d->ReadQueue);
    if (!NT_SUCCESS(st)) WdfRequestComplete(R, st);
    return; }
  case IOCTL_HID_GET_FEATURE: {                    /* Contact Count Maximum (report id 2) */
    PIRP irp = WdfRequestWdmGetIrp(R);
    PHID_XFER_PACKET p = (PHID_XFER_PACKET)irp->UserBuffer;
    if (p && p->reportBuffer && p->reportBufferLen >= 2 && p->reportId == 2) {
      p->reportBuffer[0] = 2; p->reportBuffer[1] = NFINGERS;
      WdfRequestSetInformation(R, 2);
      WdfRequestComplete(R, STATUS_SUCCESS);
    } else WdfRequestComplete(R, STATUS_INVALID_PARAMETER);
    return; }
  case IOCTL_HID_SET_FEATURE:
  case IOCTL_HID_WRITE_REPORT:
  case IOCTL_HID_SET_OUTPUT_REPORT:
  case IOCTL_HID_ACTIVATE_DEVICE:
  case IOCTL_HID_DEACTIVATE_DEVICE:
    WdfRequestComplete(R, STATUS_SUCCESS); return;
  default:
    WdfRequestComplete(R, STATUS_NOT_SUPPORTED); return;
  }
}

/* ---------- PnP ---------- */
static NTSTATUS EvtD0Entry(WDFDEVICE Dev, WDF_POWER_DEVICE_STATE Prev)
{
  PDEV_CTX d = GetDev(Dev); NTSTATUS st; PHYSICAL_ADDRESS pa;
  UNREFERENCED_PARAMETER(Prev);
  d->Sda = 18; d->Scl = 19;
  if (!d->Tlmm) {
    pa.QuadPart = TLMM_PHYS;
    d->Tlmm = (volatile UCHAR *)MmMapIoSpace(pa, TLMM_SIZE, MmNonCached);
    if (!d->Tlmm) { VT_FAIL(10, 0); return STATUS_INSUFFICIENT_RESOURCES; }
  }
  PinsInit(d);
  st = TouchInit(d);
  if (!NT_SUCCESS(st)) { VT_FAIL(20, st); return st; }
  WdfIoQueueStart(d->ReadQueue);
  WdfTimerStart(d->Timer, WDF_REL_TIMEOUT_IN_MS(POLL_MS));
  return STATUS_SUCCESS;
}
static NTSTATUS EvtD0Exit(WDFDEVICE Dev, WDF_POWER_DEVICE_STATE Target)
{
  PDEV_CTX d = GetDev(Dev); UNREFERENCED_PARAMETER(Target);
  WdfTimerStop(d->Timer, TRUE);
  WdfIoQueueStopSynchronously(d->ReadQueue);
  return STATUS_SUCCESS;
}
static VOID EvtCleanup(WDFOBJECT o)
{
  PDEV_CTX d = GetDev((WDFDEVICE)o);
  if (d->Tlmm) { MmUnmapIoSpace((PVOID)d->Tlmm, TLMM_SIZE); d->Tlmm = NULL; }
}

static NTSTATUS EvtDeviceAdd(WDFDRIVER Drv, PWDFDEVICE_INIT Init)
{
  NTSTATUS st; WDFDEVICE dev; PDEV_CTX d;
  WDF_OBJECT_ATTRIBUTES a; WDF_PNPPOWER_EVENT_CALLBACKS pnp;
  WDF_IO_QUEUE_CONFIG qc; WDF_TIMER_CONFIG tc; WDFQUEUE q;
  UNREFERENCED_PARAMETER(Drv);

  WdfFdoInitSetFilter(Init);
  WDF_PNPPOWER_EVENT_CALLBACKS_INIT(&pnp);
  pnp.EvtDeviceD0Entry = EvtD0Entry;
  pnp.EvtDeviceD0Exit  = EvtD0Exit;
  WdfDeviceInitSetPnpPowerEventCallbacks(Init, &pnp);

  WDF_OBJECT_ATTRIBUTES_INIT_CONTEXT_TYPE(&a, DEV_CTX);
  a.EvtCleanupCallback = EvtCleanup;
  st = WdfDeviceCreate(&Init, &a, &dev);
  if (!NT_SUCCESS(st)) { VT_FAIL(1, st); return st; }
  d = GetDev(dev);

  WDF_IO_QUEUE_CONFIG_INIT_DEFAULT_QUEUE(&qc, WdfIoQueueDispatchParallel);
  qc.EvtIoInternalDeviceControl = EvtIoInternal;
  st = WdfIoQueueCreate(dev, &qc, WDF_NO_OBJECT_ATTRIBUTES, &q);
  if (!NT_SUCCESS(st)) { VT_FAIL(2, st); return st; }

  WDF_IO_QUEUE_CONFIG_INIT(&qc, WdfIoQueueDispatchManual);
  st = WdfIoQueueCreate(dev, &qc, WDF_NO_OBJECT_ATTRIBUTES, &d->ReadQueue);
  if (!NT_SUCCESS(st)) { VT_FAIL(3, st); return st; }

  WDF_TIMER_CONFIG_INIT_PERIODIC(&tc, EvtTimer, POLL_MS);
  tc.AutomaticSerialization = FALSE;
  WDF_OBJECT_ATTRIBUTES_INIT(&a);
  a.ParentObject = dev;
  st = WdfTimerCreate(&tc, &a, &d->Timer);     /* DISPATCH_LEVEL (el passive-level no es soportado aqui) */
  if (!NT_SUCCESS(st)) VT_FAIL(5, st);
  return st;
}

DRIVER_INITIALIZE DriverEntry;
NTSTATUS DriverEntry(PDRIVER_OBJECT DriverObject, PUNICODE_STRING RegistryPath)
{
  WDF_DRIVER_CONFIG cfg;
  WDF_DRIVER_CONFIG_INIT(&cfg, EvtDeviceAdd);
  cfg.DriverPoolTag = VT_TAG;
  return WdfDriverCreate(DriverObject, RegistryPath, WDF_NO_OBJECT_ATTRIBUTES, &cfg, WDF_NO_HANDLE);
}
