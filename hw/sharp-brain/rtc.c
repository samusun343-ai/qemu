/*
 * i.MX28 RTC emulation (stmp3xxx RTC block).
 *
 * Copyright (c) 2026 samusun343-ai
 *
 * This work is licensed under the terms of the GNU GPL, version 2 or
 * later. See the COPYING file in the top-level directory.
 *
 * HW_RTC, base 0x80056000 (as mapped by the SoC code in imx28.c).
 * The block carries a battery-backed seconds/milliseconds counter
 * plus six "persistent" registers that survive resets; the Windows
 * CE power driver arms PERSISTENT0.AUTO_RESTART (bit 17) and polls
 * until it reads back, and the OAL refuses to use the RTC unless the
 * VERSION register identifies a present block.
 *
 * Registers (stmp 16-byte layout):
 *   CTRL          0x00   (SFTRST/CLKGATE coupling, IRQ enables)
 *   STAT          0x10
 *   MILLISECONDS  0x20   free-running ms (write re-phases)
 *   SECONDS       0x30   wall-clock seconds (write sets the epoch)
 *   ALARM         0x40   (compared against SECONDS; a match
 *                         latches CTRL.ALARM_IRQ, see below)
 *   WATCHDOG      0x50   (stored; reset not modelled yet)
 *   PERSISTENT0-5 0x60..0xb0
 *   DEBUG         0xc0
 *   VERSION       0xd0   (IMX28RM Rev. 2, ch. 22 memory map:
 *                         0x02030000; also answered at 0x130,
 *                         where this model originally placed it)
 *
 * IRQ: ICOLL 29 (alarm / onemsec).  The alarm compare is
 * implemented: when the seconds counter reaches ALARM (with the
 * alarm function enabled in PERSISTENT0), CTRL.ALARM_IRQ latches
 * and the line asserts while CTRL.ALARM_IRQ_EN is set.  The
 * periodic ONEMSEC_IRQ is not generated (no guest uses it).
 */

#include "qemu/osdep.h"
#include "qemu/log.h"
#include "qemu/timer.h"
#include "hw/core/irq.h"
#include "brain.h"

#define HW_RTC_CTRL           0x000
#define HW_RTC_STAT           0x010
#define HW_RTC_MILLISECONDS   0x020
#define HW_RTC_SECONDS        0x030
#define HW_RTC_ALARM          0x040
#define HW_RTC_WATCHDOG       0x050
#define HW_RTC_PERSISTENT(n)  (0x060 + (n) * 0x10)
#define HW_RTC_DEBUG          0x0c0
#define HW_RTC_VERSION        0x0d0
/* the offset this model originally used for VERSION; kept as an
 * alias answering the same value, in case a guest header uses it */
#define HW_RTC_VERSION_ALIAS  0x130

#define BM_RTC_CTRL_SFTRST        (1u << 31)
#define BM_RTC_CTRL_CLKGATE       (1u << 30)
#define BM_RTC_CTRL_ALARM_IRQ_EN   (1u << 0)
#define BM_RTC_CTRL_ONEMSEC_IRQ_EN (1u << 1)
#define BM_RTC_CTRL_ALARM_IRQ     (1u << 2)
#define BM_RTC_CTRL_ONEMSEC_IRQ   (1u << 3)
#define BM_RTC_CTRL_WATCHDOGEN    (1u << 4)
#define BM_RTC_CTRL_IRQ           (BM_RTC_CTRL_ALARM_IRQ | \
                                   BM_RTC_CTRL_ONEMSEC_IRQ)

#define BM_RTC_PERSISTENT0_ALARM_EN       (1u << 2)
#define BM_RTC_PERSISTENT0_AUTO_RESTART   (1u << 17)

/*
 * HW_RTC_STAT read-only capability bits (checked by EBOOT InitRTC and
 * the kernel OAL):
 *   bit 31 RTC_PRESENT   - "ERROR: InitRTC: NO RTC Present!" if 0
 *   bit 30 ALARM_PRESENT - "ERROR: InitRTC: NO ALARM Present!" if 0
 *   bit 29 WATCHDOG_PRESENT (IMX28RM Rev. 2, section 22.8.2; the
 *   RM's example code checks it like the other two)
 * The writable handshake bits (STALE/NEW_REGS, 0xff0000) stay clear so
 * the post-reset poll loops complete immediately.
 */
#define BM_RTC_STAT_RTC_PRESENT    (1u << 31)
#define BM_RTC_STAT_ALARM_PRESENT  (1u << 30)
#define BM_RTC_STAT_WATCHDOG_PRESENT (1u << 29)

/*
 * The guest's RTC PDD counts HW_RTC_SECONDS from a 2000-01-01 epoch,
 * not the Unix epoch, and treats the counter as naive local time.
 * Measured on the wire: with a Unix-epoch seed the PDD converts the
 * counter to a year-2056 date, and the OAL's boot-time RTC init
 * (OALIoCtlHalInitRTC) then resets the counter to the "last known
 * time" record EBOOT hands over in the boot-args block (signature
 * 0x3037, sourced from card sector 66) whenever the counter is more
 * than 30 days ahead of that record -- on a factory image the record
 * holds the 2020-01-01 first-run default, which the shell then
 * presents as its date/time setup page.  A counter of 0 likewise
 * reads back as 2000-01-01 00:00 (shown as "12:00 AM"), which the
 * guest treats as "date/time not set".  MXS_RTC_PDD_EPOCH_UNIX is
 * the Unix-epoch timestamp of the PDD's epoch, for converting a
 * wall-clock time into a counter value.
 */
#define MXS_RTC_PDD_EPOCH_UNIX  946684800LL   /* 2000-01-01 00:00:00 */

OBJECT_DECLARE_SIMPLE_TYPE(MxsRtcState, MXS_RTC)

typedef struct MxsRtcState {
    SysBusDevice parent_obj;
    MemoryRegion iomem;
    qemu_irq irq;

    uint32_t ctrl, stat;
    uint32_t alarm, watchdog;
    uint32_t persistent[6];
    uint32_t debug;

    QEMUTimer *alarm_timer;    /* fires when SECONDS reaches ALARM */

    int64_t sec_base_ns;       /* host ns when the seconds epoch was set */
    uint64_t epoch_seconds;    /* guest-visible seconds at sec_base_ns */
    int64_t ms_base_ns;        /* host ns when MILLISECONDS was written  */
    uint32_t ms_offset;        /* guest-visible ms value at ms_base_ns   */
    bool powered;              /* time base anchored (always-on domain)  */
} MxsRtcState;

/*
 * Read by the POWER block (misc.c) when the guest requests power-down:
 * whether PERSISTENT0.AUTO_RESTART is armed.  The CE boot chain arms
 * it during init; the CE power driver clears it on the suspend path
 * (measured, p84), so a set bit at PWD time means the guest asked for
 * the hardware's automatic power-up, a clear bit means stay off.
 */
bool mxs_rtc_auto_restart(DeviceState *dev)
{
    MxsRtcState *s = MXS_RTC(dev);

    return s->persistent[0] & BM_RTC_PERSISTENT0_AUTO_RESTART;
}

/* REG/SET/CLR/TOG alias write, shared by the register blocks below */
static void rtc_alias_write(uint32_t *reg, uint32_t off, uint32_t value)
{
    switch (off) {
    case 0:  *reg = value; break;
    case 4:  *reg |= value; break;
    case 8:  *reg &= ~value; break;
    case 12: *reg ^= value; break;
    }
}

static void rtc_irq_update(MxsRtcState *s)
{
    /*
     * The interrupt output is the latched status gated by its
     * enable (IMX28RM Rev. 2, section 22.8.1: ALARM_IRQ_EN bit 0,
     * ONEMSEC_IRQ_EN bit 1, ALARM_IRQ bit 2, ONEMSEC_IRQ bit 3).
     */
    bool irq = ((s->ctrl & BM_RTC_CTRL_ALARM_IRQ) &&
                (s->ctrl & BM_RTC_CTRL_ALARM_IRQ_EN)) ||
               ((s->ctrl & BM_RTC_CTRL_ONEMSEC_IRQ) &&
                (s->ctrl & BM_RTC_CTRL_ONEMSEC_IRQ_EN));

    qemu_set_irq(s->irq, irq);
}

static uint32_t rtc_seconds(MxsRtcState *s)
{
    int64_t now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);

    return s->epoch_seconds + (uint64_t)((now - s->sec_base_ns) / 1000000000);
}

static void rtc_alarm_timer_cb(void *opaque)
{
    MxsRtcState *s = opaque;

    /*
     * The hardware alarm compare is gated by PERSISTENT0.ALARM_EN
     * (the guest's alarm_irq_enable sets it together with
     * CTRL.ALARM_IRQ_EN): a match latches the CTRL.ALARM_IRQ
     * status bit, which the guest clears through the CTRL CLR
     * alias in its interrupt handler.
     */
    if (s->persistent[0] & BM_RTC_PERSISTENT0_ALARM_EN) {
        s->ctrl |= BM_RTC_CTRL_ALARM_IRQ;
        rtc_irq_update(s);
    }
}

/*
 * (Re)arm the alarm timer for the current ALARM / seconds-epoch
 * state.  An alarm value at or behind the current counter never
 * matches: on hardware the counter would first have to wrap all
 * the way around, so no timer is armed at all.
 */
static void rtc_alarm_reschedule(MxsRtcState *s)
{
    int32_t delta = (int32_t)(s->alarm - rtc_seconds(s));

    if (delta > 0) {
        int64_t deadline = s->sec_base_ns +
            (int64_t)(uint32_t)(s->alarm - (uint32_t)s->epoch_seconds) *
            1000000000LL;

        timer_mod(s->alarm_timer, deadline);
    } else {
        timer_del(s->alarm_timer);
    }
}

static uint32_t rtc_milliseconds(MxsRtcState *s)
{
    int64_t now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);

    return s->ms_offset + (uint32_t)((now - s->ms_base_ns) / 1000000);
}

static uint64_t rtc_read(void *opaque, hwaddr addr, unsigned size)
{
    MxsRtcState *s = opaque;
    uint32_t reg = addr & ~0xf;
    uint32_t off = addr & 0xf;

    if (off != 0) {
        return 0;
    }

    switch (reg) {
    case HW_RTC_CTRL:
        return s->ctrl;
    case HW_RTC_STAT:
        return s->stat | BM_RTC_STAT_RTC_PRESENT |
               BM_RTC_STAT_ALARM_PRESENT | BM_RTC_STAT_WATCHDOG_PRESENT;
    case HW_RTC_MILLISECONDS:
        return rtc_milliseconds(s);
    case HW_RTC_SECONDS:
        return rtc_seconds(s);
    case HW_RTC_ALARM:
        return s->alarm;
    case HW_RTC_WATCHDOG:
        return s->watchdog;
    case HW_RTC_DEBUG:
        return s->debug;
    case HW_RTC_VERSION:
    case HW_RTC_VERSION_ALIAS:
        /* IMX28RM Rev. 2, ch. 22 memory map: 0x02030000 */
        return 0x02030000;
    default:
        if (reg >= HW_RTC_PERSISTENT(0) && reg <= HW_RTC_PERSISTENT(5)) {
            return s->persistent[(reg - HW_RTC_PERSISTENT(0)) / 0x10];
        }
        break;
    }

    qemu_log_mask(LOG_UNIMP, "mxs-rtc: unimplemented read 0x%" HWADDR_PRIx
                  "\n", addr);
    return 0;
}

static void rtc_write(void *opaque, hwaddr addr, uint64_t value,
                      unsigned size)
{
    MxsRtcState *s = opaque;
    uint32_t reg = addr & ~0xf;
    uint32_t off = addr & 0xf;

    if (reg >= HW_RTC_PERSISTENT(0) && reg <= HW_RTC_PERSISTENT(5)) {
        int n = (reg - HW_RTC_PERSISTENT(0)) / 0x10;

        rtc_alias_write(&s->persistent[n], off, value);
        return;
    }

    switch (reg) {
    case HW_RTC_CTRL:
    {
        uint32_t old = s->ctrl;
        uint32_t status = s->ctrl & BM_RTC_CTRL_IRQ;

        rtc_alias_write(&s->ctrl, off, value);
        /*
         * ALARM_IRQ / ONEMSEC_IRQ are hardware status bits: a
         * register, SET or TOG write cannot raise them; they latch
         * on the hardware event and clear only when the guest
         * writes the bit through the CLR alias (which is what the
         * stmp3xxx-rtc interrupt handler does).
         */
        if (off == 8) {
            status &= ~value;
        }
        s->ctrl = (s->ctrl & ~BM_RTC_CTRL_IRQ) | status;
        /* SFTRST rising edge gates the clock (guest reset poll) */
        if (!(old & BM_RTC_CTRL_SFTRST) && (s->ctrl & BM_RTC_CTRL_SFTRST)) {
            s->ctrl |= BM_RTC_CTRL_CLKGATE;
        }
        if (s->ctrl & BM_RTC_CTRL_WATCHDOGEN) {
            qemu_log_mask(LOG_UNIMP, "mxs-rtc: watchdog enabled "
                          "(0x%x); reset not modelled yet\n",
                          s->watchdog);
        }
        rtc_irq_update(s);
        return;
    }
    case HW_RTC_STAT:
        s->stat &= ~value;
        return;
    case HW_RTC_MILLISECONDS:
        s->ms_base_ns = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
        s->ms_offset = value;
        return;
    case HW_RTC_SECONDS:
        s->sec_base_ns = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
        s->epoch_seconds = value;
        rtc_alarm_reschedule(s);
        return;
    case HW_RTC_ALARM:
        s->alarm = value;
        rtc_alarm_reschedule(s);
        return;
    case HW_RTC_WATCHDOG:
        s->watchdog = value;
        return;
    case HW_RTC_DEBUG:
        s->debug = value;
        return;
    case HW_RTC_VERSION:
    case HW_RTC_VERSION_ALIAS:
        return;    /* read-only */
    default:
        break;
    }

    qemu_log_mask(LOG_UNIMP, "mxs-rtc: unimplemented write 0x%" HWADDR_PRIx
                  " = 0x%" PRIx64 "\n", addr, value);
}

static const MemoryRegionOps rtc_ops = {
    .read = rtc_read,
    .write = rtc_write,
    .endianness = DEVICE_NATIVE_ENDIAN,
    .impl.min_access_size = 4,
    .impl.max_access_size = 4,
};

static void rtc_reset(DeviceState *dev)
{
    MxsRtcState *s = MXS_RTC(dev);

    s->ctrl = 0;
    s->stat = 0;
    s->alarm = 0;
    s->watchdog = 0;
    s->debug = 0;
    /* persistent registers survive resets (battery backed) */
    /*
     * The counters live in the same always-on domain: on the real
     * SoC they are cleared only by the RTC power-on reset, never by
     * a system reset. The guest's suspend is a reset-resume (wake
     * runs EBOOT, which checks the resume info in RAM and lets the
     * kernel restore the system time from HW_RTC_SECONDS), so
     * re-anchoring the time base here would zero the clock at every
     * resume. Anchor it once, at power-on.
     */
    if (!s->powered) {
        s->sec_base_ns = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
        /*
         * The counter lives in the battery-backed always-on domain:
         * on the real unit it is set once by the user and then keeps
         * running across power cycles, so a cold start never sees the
         * unset (epoch 0) value on a device that has been through its
         * first-run setup.  Seed it from the host wall clock so the
         * guest clock is valid at every launch; the guest can still
         * overwrite it by writing HW_RTC_SECONDS.  The value must be
         * in the guest PDD's frame (naive local time counted from
         * the 2000-01-01 epoch, see MXS_RTC_PDD_EPOCH_UNIX): a
         * Unix-epoch seed converts to a year-2056 date in that frame,
         * which the OAL's boot-time RTC init treats as a corrupt
         * clock and resets to the card's last-known-time record, so
         * the guest never shows the host time.
         */
        {
            GDateTime *now = g_date_time_new_now_local();
            int64_t local_seconds = g_date_time_to_unix(now) +
                (int64_t)(g_date_time_get_utc_offset(now) /
                          G_TIME_SPAN_SECOND);

            g_date_time_unref(now);
            s->epoch_seconds = local_seconds > MXS_RTC_PDD_EPOCH_UNIX ?
                (uint64_t)(local_seconds - MXS_RTC_PDD_EPOCH_UNIX) : 0;
        }
        s->ms_base_ns = s->sec_base_ns;
        s->ms_offset = 0;
        /*
         * Power-on values (IMX28RM Rev. 2, ch. 22 memory map):
         * HW_RTC_WATCHDOG resets to all-ones and PERSISTENT0 to
         * 0x100 (its millisecond-resolution field, bits 12:8,
         * at the 1 ms setting).  Both live in the always-on
         * domain, so they are anchored here, once.
         */
        s->watchdog = 0xffffffff;
        s->persistent[0] = 0x00000100;
        s->powered = true;
    }
    rtc_alarm_reschedule(s);
    rtc_irq_update(s);
}

static void rtc_init(Object *obj)
{
    MxsRtcState *s = MXS_RTC(obj);
    SysBusDevice *sbd = SYS_BUS_DEVICE(obj);

    memory_region_init_io(&s->iomem, obj, &rtc_ops, s, "mxs-rtc", 0x2000);
    sysbus_init_mmio(sbd, &s->iomem);
    sysbus_init_irq(sbd, &s->irq);
    s->alarm_timer = timer_new_ns(QEMU_CLOCK_VIRTUAL,
                                  rtc_alarm_timer_cb, s);
}

static void rtc_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);

    dc->desc = "i.MX28 RTC (stmp3xxx block)";
    device_class_set_legacy_reset(dc, rtc_reset);
}

static const TypeInfo rtc_info = {
    .name = TYPE_MXS_RTC,
    .parent = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(MxsRtcState),
    .instance_init = rtc_init,
    .class_init = rtc_class_init,
};

static void rtc_register(void)
{
    type_register_static(&rtc_info);
}
type_init(rtc_register)
