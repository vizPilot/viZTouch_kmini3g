// TSC1 para VizTouch: sin recursos, sin dependencias (el driver mapea el TLMM él mismo).
Device (TSC1)
{
    Name (_HID, "VIZ0TSC")
    Name (_UID, One)
    Method (_STA, 0, NotSerialized) { Return (0x0F) }
    Name (_CRS, ResourceTemplate () { })
}
