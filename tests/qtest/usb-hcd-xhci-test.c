/*
 * QTest testcase for USB xHCI controller
 *
 * Copyright (c) 2014 HUAWEI TECHNOLOGIES CO., LTD.
 *
 * This work is licensed under the terms of the GNU GPL, version 2 or later.
 * See the COPYING file in the top-level directory.
 */

#include "qemu/osdep.h"
#include "libqtest-single.h"
#include "libqos/usb.h"
#include "libqos/malloc-pc.h"
#include "qobject/qdict.h"

/* capability registers */
#define XHCI_CAPLENGTH          0x00
#define XHCI_HCSPARAMS1         0x04
#define XHCI_HCCPARAMS1         0x10
#define XHCI_DBOFF              0x14
#define XHCI_RTSOFF             0x18
/* operational registers */
#define XHCI_USBCMD             0x00
#define XHCI_USBSTS             0x04
#define XHCI_CRCR               0x18
#define XHCI_DCBAAP             0x30
#define XHCI_CONFIG             0x38
#define XHCI_PORTSC(n)          (0x400 + 0x10 * (n))
/* interrupter 0, relative to the runtime registers */
#define XHCI_ERSTSZ             0x28
#define XHCI_ERSTBA             0x30
#define XHCI_ERDP               0x38

#define USBCMD_RS               (1 << 0)
#define USBCMD_HCRST            (1 << 1)
#define USBCMD_LHCRST           (1 << 7)
#define USBSTS_HCH              (1 << 0)
#define USBSTS_HCE              (1 << 12)
#define PORTSC_CCS              (1 << 0)
#define PORTSC_PED              (1 << 1)
#define PORTSC_CSC              (1 << 17)
#define PORTSC_PR               (1 << 4)
#define PORTSC_PP               (1 << 9)
#define CRCR_RCS                (1 << 0)
#define HCCPARAMS1_CSZ          (1 << 2)
#define ERDP_EHB                (1 << 3)

#define TRB_C                   (1 << 0)
#define TRB_TR_IOC              (1 << 5)
#define TRB_TR_SIA              (1U << 31)
#define TRB_TYPE(t)             ((t) << 10)
#define TRB_GET_TYPE(control)   (((control) >> 10) & 0x3f)
#define TRB_GET_CCODE(status)   ((status) >> 24)
#define TRB_GET_SLOT(control)   ((control) >> 24)

#define TR_NORMAL              1
#define TR_ISOCH                5
#define CR_ENABLE_SLOT          9
#define CR_ADDRESS_DEVICE       11
#define CR_CONFIGURE_ENDPOINT   12
#define CR_EVALUATE_CONTEXT     13
#define CR_STOP_ENDPOINT        15
#define CR_SET_TR_DEQUEUE       16
#define CR_SET_LATENCY_TOLERANCE 20
#define CR_NOOP                 23
#define ER_PORT_STATUS_CHANGE   34
#define ER_TRANSFER             32
#define ER_COMMAND_COMPLETE     33
#define CC_SUCCESS              1
#define CC_TRB_ERROR            5

#define EP_TYPE_ISOCH_OUT       1
#define EP_TYPE_CONTROL         4
#define EP_TYPE_ISOCH_IN        5
#define EP_TYPE_INTR_IN         7

#define XHCI_RING_TRBS          64
#define XHCI_MAX_ER_SEGS        4
#define XHCI_MICROFRAME_NS      125000
/* in the PCI hole of the pc machine, nothing is mapped there */
#define XHCI_UNASSIGNED_ADDR    0xf0000000

typedef struct XHCITest {
    QTestState *qts;
    QGuestAllocator alloc;
    QPCIBus *bus;
    struct qhc hc;
    uint32_t oper, runtime, doorbell;
    uint64_t dcbaa, cmd_ring, input_ctx, output_ctx;
    uint64_t event_ring[XHCI_MAX_ER_SEGS];
    unsigned int er_segs, er_seg_trbs;
    unsigned int cmd_idx, event_seg, event_idx;
    bool event_ccs;
    unsigned int ctx_size;
    unsigned int port, slot;
} XHCITest;

static void wait_device_deleted_event(QTestState *qtest, const char *id)
{
    QDict *resp, *data;
    const char *device;

    /*
     * Other devices might get removed along with the removed device. Skip
     * these. The device of interest will be the last one.
     */
    for (;;) {
        resp = qtest_qmp_eventwait_ref(qtest, "DEVICE_DELETED");
        data = qdict_get_qdict(resp, "data");
        device = data ? qdict_get_try_str(data, "device") : NULL;
        if (device && !strcmp(device, id)) {
            qobject_unref(resp);
            break;
        }
        qobject_unref(resp);
    }
}

/*
 * Regression test for the xHCI-PCI "host" strong-link reference cycle.
 *
 * The xHCI PCI wrapper embeds an xhci-core child whose strong "host" link
 * points back at the PCI device, forming a refcount cycle. If
 * usb_xhci_pci_exit() does not break that cycle, the device's refcount never
 * reaches 0 on unplug, device_finalize() never runs, and therefore the
 * DEVICE_DELETED event (emitted from device_finalize()) is never sent.
 *
 * This test hot-plugs an xHCI controller into an ACPI-hotpluggable bus,
 * requests its removal and waits for DEVICE_DELETED. Without the fix the event
 * is never delivered (device_finalize() is blocked), so the test would
 * hang/time out.
 */
static void test_xhci_unplug_finalize(void)
{
    QTestState *qtest;
    const char *arch = qtest_get_arch();

    if (strcmp(arch, "i386") != 0 && strcmp(arch, "x86_64") != 0) {
        g_test_skip("Test only runs on x86 (ACPI PCI hotplug)");
        return;
    }
    if (!qtest_has_device("nec-usb-xhci")) {
        g_test_skip("Device nec-usb-xhci not available");
        return;
    }

    qtest = qtest_initf("-machine pc");

    qtest_qmp_device_add(qtest, "nec-usb-xhci", "xhci-finalize", "{}");

    /*
     * Request device removal. As the guest is not running, the unplug request
     * won't be processed until the next system reset, which performs the
     * removal and triggers device_finalize() (and thus DEVICE_DELETED).
     */
    qtest_qmp_device_del_send(qtest, "xhci-finalize");
    qtest_system_reset_nowait(qtest);
    wait_device_deleted_event(qtest, "xhci-finalize");

    qtest_quit(qtest);
}

static void test_xhci_hotplug(void)
{
    usb_test_hotplug(global_qtest, "xhci", "1", NULL);
}

static void test_usb_uas_hotplug(void)
{
    QTestState *qts = global_qtest;

    qtest_qmp_device_add(qts, "usb-uas", "uas", "{}");
    qtest_qmp_device_add(qts, "scsi-hd", "scsihd", "{'drive': 'drive0'}");

    /* TODO:
        UAS HBA driver in libqos, to check that
        added disk is visible after BUS rescan
    */

    qtest_qmp_device_del(qts, "scsihd");
    qtest_qmp_device_del(qts, "uas");
}

static void test_usb_ccid_hotplug(void)
{
    QTestState *qts = global_qtest;

    qtest_qmp_device_add(qts, "usb-ccid", "ccid", "{}");
    qtest_qmp_device_del(qts, "ccid");
    /* check the device can be added again */
    qtest_qmp_device_add(qts, "usb-ccid", "ccid", "{}");
    qtest_qmp_device_del(qts, "ccid");
}

static uint32_t xhci_readl(XHCITest *x, uint32_t off)
{
    return qpci_io_readl(x->hc.dev, x->hc.bar, off);
}

static void xhci_writel(XHCITest *x, uint32_t off, uint32_t val)
{
    qpci_io_writel(x->hc.dev, x->hc.bar, off, val);
}

static void xhci_writeq(XHCITest *x, uint32_t off, uint64_t val)
{
    xhci_writel(x, off, val);
    xhci_writel(x, off + 4, val >> 32);
}

static uint64_t xhci_alloc_page(XHCITest *x)
{
    uint64_t addr = guest_alloc(&x->alloc, 0x1000);

    qtest_memset(x->qts, addr, 0, 0x1000);
    return addr;
}

static void xhci_write_trb(XHCITest *x, uint64_t addr, uint64_t parameter,
                           uint32_t status, uint32_t control)
{
    qtest_writeq(x->qts, addr, parameter);
    qtest_writel(x->qts, addr + 8, status);
    qtest_writel(x->qts, addr + 12, control);
}

/* Fetch the next event if there is one. Does not advance the clock. */
static bool xhci_next_event(XHCITest *x, uint32_t *status, uint32_t *control)
{
    uint64_t addr = x->event_ring[x->event_seg] + 16 * x->event_idx;
    uint32_t c = qtest_readl(x->qts, addr + 12);

    if (!(c & TRB_C) != !x->event_ccs) {
        return false;
    }
    if (status) {
        *status = qtest_readl(x->qts, addr + 8);
    }
    if (control) {
        *control = c;
    }
    if (++x->event_idx == x->er_seg_trbs) {
        x->event_idx = 0;
        if (++x->event_seg == x->er_segs) {
            x->event_seg = 0;
            x->event_ccs = !x->event_ccs;
        }
    }
    addr = x->event_ring[x->event_seg] + 16 * x->event_idx;
    xhci_writeq(x, x->runtime + XHCI_ERDP, addr | ERDP_EHB);
    return true;
}

/* Submit a command and return its completion code. */
static unsigned int xhci_submit_command(XHCITest *x, uint64_t parameter,
                                        uint32_t control, unsigned int *slot)
{
    uint32_t status;

    g_assert_cmpuint(x->cmd_idx, <, XHCI_RING_TRBS);
    xhci_write_trb(x, x->cmd_ring + 16 * x->cmd_idx++, parameter, 0,
                   control | TRB_C);
    xhci_writel(x, x->doorbell, 0);

    g_assert_true(xhci_next_event(x, &status, &control));
    g_assert_cmpuint(TRB_GET_TYPE(control), ==, ER_COMMAND_COMPLETE);
    if (slot) {
        *slot = TRB_GET_SLOT(control);
    }
    return TRB_GET_CCODE(status);
}

/* Submit a command that has to succeed and return the slot ID. */
static unsigned int xhci_command(XHCITest *x, uint64_t parameter,
                                 uint32_t control)
{
    unsigned int slot;

    g_assert_cmpuint(xhci_submit_command(x, parameter, control, &slot), ==,
                     CC_SUCCESS);
    return slot;
}

/* Address of entry @idx (0 = slot or input control context) of a context */
static uint64_t xhci_ctx(XHCITest *x, uint64_t ctx, unsigned int idx)
{
    return ctx + idx * x->ctx_size;
}

/*
 * Start qemu-xhci with the properties @xhci_opts and one USB device, give
 * it an event ring of @er_segs segments, run the controller, enable a slot
 * for the device and fill in the input context for Address Device.
 */
static void xhci_test_init_opts(XHCITest *x, const char *xhci_opts,
                                unsigned int er_segs, const char *usb_device)
{
    uint64_t erst, ep0_ring;
    unsigned int maxports, i;

    memset(x, 0, sizeof(*x));
    /* pit=off: a long clock step would run the i8254 timer all the way */
    x->qts = qtest_initf("-machine pc,pit=off -nodefaults "
                         "-device qemu-xhci,id=xhci,addr=04.0%s %s",
                         xhci_opts, usb_device);
    pc_alloc_init(&x->alloc, x->qts, ALLOC_NO_FLAGS);
    x->bus = qpci_new_pc(x->qts, NULL);
    qusb_pci_init_one(x->bus, &x->hc, QPCI_DEVFN(4, 0), 0);

    x->ctx_size = xhci_readl(x, XHCI_HCCPARAMS1) & HCCPARAMS1_CSZ ? 64 : 32;
    g_assert_cmpuint(er_segs, >=, 1);
    g_assert_cmpuint(er_segs, <=, XHCI_MAX_ER_SEGS);
    x->er_segs = er_segs;
    /* small segments, so that a test can go round them all */
    x->er_seg_trbs = er_segs == 1 ? XHCI_RING_TRBS : 16;
    x->event_ccs = true;
    x->oper = qpci_io_readb(x->hc.dev, x->hc.bar, XHCI_CAPLENGTH);
    x->runtime = xhci_readl(x, XHCI_RTSOFF) & ~0x1f;
    x->doorbell = xhci_readl(x, XHCI_DBOFF) & ~0x3;
    maxports = xhci_readl(x, XHCI_HCSPARAMS1) >> 24;

    xhci_writel(x, x->oper + XHCI_USBCMD, USBCMD_HCRST);
    g_assert_false(xhci_readl(x, x->oper + XHCI_USBCMD) & USBCMD_HCRST);

    x->dcbaa = xhci_alloc_page(x);
    erst = xhci_alloc_page(x);
    x->cmd_ring = xhci_alloc_page(x);
    for (i = 0; i < er_segs; i++) {
        x->event_ring[i] = xhci_alloc_page(x);
        qtest_writeq(x->qts, erst + 16 * i, x->event_ring[i]);
        qtest_writel(x->qts, erst + 16 * i + 8, x->er_seg_trbs);
    }
    x->input_ctx = xhci_alloc_page(x);

    xhci_writel(x, x->oper + XHCI_CONFIG, 1);
    xhci_writeq(x, x->oper + XHCI_DCBAAP, x->dcbaa);
    xhci_writel(x, x->runtime + XHCI_ERSTSZ, er_segs);
    xhci_writeq(x, x->runtime + XHCI_ERSTBA, erst);
    xhci_writeq(x, x->runtime + XHCI_ERDP, x->event_ring[0] | ERDP_EHB);
    xhci_writeq(x, x->oper + XHCI_CRCR, x->cmd_ring | CRCR_RCS);
    xhci_writel(x, x->oper + XHCI_USBCMD, USBCMD_RS);
    g_assert_false(xhci_readl(x, x->oper + XHCI_USBSTS) & USBSTS_HCH);

    for (x->port = 0; x->port < maxports; x->port++) {
        if (xhci_readl(x, x->oper + XHCI_PORTSC(x->port)) & PORTSC_CCS) {
            break;
        }
    }
    g_assert_cmpuint(x->port, <, maxports);
    xhci_writel(x, x->oper + XHCI_PORTSC(x->port), PORTSC_PP | PORTSC_PR);
    while (xhci_next_event(x, NULL, NULL)) {
        /* drop the port status change events */
    }

    x->slot = xhci_command(x, 0, TRB_TYPE(CR_ENABLE_SLOT));
    x->output_ctx = xhci_alloc_page(x);
    qtest_writeq(x->qts, x->dcbaa + 8 * x->slot, x->output_ctx);

    /* input control context: add slot and ep0 */
    qtest_writel(x->qts, x->input_ctx + 0x04, 0x3);
    /* slot context: one context entry, root hub port */
    qtest_writel(x->qts, xhci_ctx(x, x->input_ctx, 1), 1 << 27);
    qtest_writel(x->qts, xhci_ctx(x, x->input_ctx, 1) + 4,
                 (x->port + 1) << 16);
    /* ep0 context */
    ep0_ring = xhci_alloc_page(x);
    qtest_writel(x->qts, xhci_ctx(x, x->input_ctx, 2) + 4,
                 (64 << 16) | (EP_TYPE_CONTROL << 3));
    qtest_writeq(x->qts, xhci_ctx(x, x->input_ctx, 2) + 8, ep0_ring | 1);
}

static void xhci_test_init(XHCITest *x, const char *usb_device)
{
    xhci_test_init_opts(x, "", 1, usb_device);
}

/* xhci_test_init(), then bring the device to the Addressed state. */
static void xhci_test_start(XHCITest *x, const char *usb_device)
{
    xhci_test_init(x, usb_device);
    xhci_command(x, x->input_ctx,
                 TRB_TYPE(CR_ADDRESS_DEVICE) | (x->slot << 24));
}

/* Returns the address of the transfer ring. */
static uint64_t xhci_configure_ep(XHCITest *x, unsigned int epid,
                                  unsigned int type, unsigned int interval,
                                  unsigned int max_packet)
{
    uint64_t ring = xhci_alloc_page(x);
    uint64_t epctx = xhci_ctx(x, x->input_ctx, epid + 1);

    qtest_memset(x->qts, x->input_ctx, 0, 0x1000);
    qtest_writel(x->qts, x->input_ctx + 0x04, (1 << epid) | 1);
    qtest_writel(x->qts, xhci_ctx(x, x->input_ctx, 1), epid << 27);
    qtest_writel(x->qts, xhci_ctx(x, x->input_ctx, 1) + 4,
                 (x->port + 1) << 16);
    qtest_writel(x->qts, epctx + 0x00, interval << 16);
    qtest_writel(x->qts, epctx + 0x04, (max_packet << 16) | (type << 3));
    qtest_writeq(x->qts, epctx + 0x08, ring | 1);
    xhci_command(x, x->input_ctx,
                 TRB_TYPE(CR_CONFIGURE_ENDPOINT) | (x->slot << 24));
    return ring;
}

static void xhci_test_end(XHCITest *x)
{
    g_free(x->hc.dev);
    qpci_free_pc(x->bus);
    alloc_destroy(&x->alloc);
    qtest_quit(x->qts);
}

static bool xhci_test_supported(const char *usb_device)
{
    const char *arch = qtest_get_arch();

    if (strcmp(arch, "i386") != 0 && strcmp(arch, "x86_64") != 0) {
        g_test_skip("Test only runs on x86 (pc machine)");
        return false;
    }
    if (!qtest_has_device("qemu-xhci") || !qtest_has_device(usb_device)) {
        g_test_skip("Devices not available");
        return false;
    }
    return true;
}

/*
 * Address Device reads the output context pointer from the DCBAA. Point
 * DCBAAP at unassigned memory: the command has to fail instead of carrying
 * on with the zero the failed read leaves behind, which used to put the
 * contexts at guest address 0 and still report Success.
 */
static void test_xhci_address_device_dcbaa_read_error(void)
{
    uint8_t fill[64], low_mem[sizeof(fill)];
    unsigned int ccode;
    XHCITest x;

    if (!xhci_test_supported("usb-kbd")) {
        return;
    }

    xhci_test_init(&x, "-device usb-kbd");
    memset(fill, 0xaa, sizeof(fill));
    qtest_memwrite(x.qts, 0, fill, sizeof(fill));
    xhci_writeq(&x, x.oper + XHCI_DCBAAP, XHCI_UNASSIGNED_ADDR);

    ccode = xhci_submit_command(&x, x.input_ctx,
                                TRB_TYPE(CR_ADDRESS_DEVICE) | (x.slot << 24),
                                NULL);
    g_assert_cmpuint(ccode, ==, CC_TRB_ERROR);
    g_assert_cmphex(xhci_readl(&x, x.oper + XHCI_USBSTS) & USBSTS_HCE, ==,
                    USBSTS_HCE);
    qtest_memread(x.qts, 0, low_mem, sizeof(low_mem));
    g_assert_cmpmem(low_mem, sizeof(low_mem), fill, sizeof(fill));

    /* The failed command left the slot usable. */
    xhci_writeq(&x, x.oper + XHCI_DCBAAP, x.dcbaa);
    xhci_command(&x, x.input_ctx,
                 TRB_TYPE(CR_ADDRESS_DEVICE) | (x.slot << 24));

    xhci_test_end(&x);
}

/*
 * An isoch TD with SIA set is run at the next interval boundary. That has to
 * hold once the microframe index no longer fits in 32 bits as well.
 */
static void test_xhci_isoch_mfindex_32bit(void)
{
    const unsigned int interval = 6;
    uint32_t control;
    uint64_t ring;
    XHCITest x;

    if (!xhci_test_supported("usb-audio")) {
        return;
    }

    xhci_test_start(&x, "-audiodev none,id=snd0 "
                        "-device usb-audio,audiodev=snd0");
    ring = xhci_configure_ep(&x, 2, EP_TYPE_ISOCH_OUT, interval, 64);

    /* Go past 2^32 microframes and stop off an interval boundary. */
    qtest_clock_step(x.qts, (1ULL << 32) * XHCI_MICROFRAME_NS);
    qtest_clock_step(x.qts, 5 * XHCI_MICROFRAME_NS);

    xhci_write_trb(&x, ring, xhci_alloc_page(&x), 64,
                   TRB_TYPE(TR_ISOCH) | TRB_TR_SIA | TRB_TR_IOC | TRB_C);
    xhci_writel(&x, x.doorbell + 4 * x.slot, 2);
    g_assert_false(xhci_next_event(&x, NULL, NULL));

    /*
     * The streaming interface has not been enabled, so usb-audio stalls the
     * TD. What matters is when that happens.
     */
    qtest_clock_step(x.qts, XHCI_MICROFRAME_NS << interval);
    g_assert_true(xhci_next_event(&x, NULL, &control));
    g_assert_cmpuint(TRB_GET_TYPE(control), ==, ER_TRANSFER);

    xhci_test_end(&x);
}

static void test_xhci_intr_mfindex_32bit(void)
{
    const unsigned int interval = 6;
    const uint8_t expected[] = { 0, 0, 4, 0, 0, 0, 0, 0 };
    uint8_t report[sizeof(expected)];
    uint32_t status, control;
    uint64_t ring, data;
    XHCITest x;

    if (!xhci_test_supported("usb-kbd")) {
        return;
    }

    xhci_test_start(&x, "-device usb-kbd");
    ring = xhci_configure_ep(&x, 3, EP_TYPE_INTR_IN, interval, 8);
    data = xhci_alloc_page(&x);

    qtest_clock_step(x.qts, ((1ULL << 32) + 5) * XHCI_MICROFRAME_NS);
    /* A ready report makes an early transfer observable. */
    qtest_qmp_assert_success(x.qts,
        "{'execute': 'input-send-event', 'arguments': {'events': ["
        "{'type': 'key', 'data': {'down': true, "
        "'key': {'type': 'qcode', 'data': 'a'}}}]}}");

    xhci_write_trb(&x, ring, data, sizeof(report),
                   TRB_TYPE(TR_NORMAL) | TRB_TR_IOC | TRB_C);
    xhci_writel(&x, x.doorbell + 4 * x.slot, 3);
    g_assert_false(xhci_next_event(&x, NULL, NULL));

    qtest_clock_step(x.qts,
                     ((1U << interval) - 5) * XHCI_MICROFRAME_NS - 1);
    g_assert_false(xhci_next_event(&x, NULL, NULL));
    qtest_clock_step(x.qts, 1);
    g_assert_true(xhci_next_event(&x, &status, &control));
    g_assert_cmpuint(TRB_GET_TYPE(control), ==, ER_TRANSFER);
    g_assert_cmpuint(TRB_GET_CCODE(status), ==, CC_SUCCESS);
    qtest_memread(x.qts, data, report, sizeof(report));
    g_assert_cmpmem(report, sizeof(report), expected, sizeof(expected));

    xhci_test_end(&x);
}

/*
 * The endpoint type in the endpoint context is whatever the guest says. Tell
 * the controller that the interrupt endpoint of usb-kbd is isoch. The idle
 * keyboard NAKs, and the TD has to stay pending when first the kick timer and
 * then a doorbell retry it.
 */
static void test_xhci_isoch_ep_type_mismatch(void)
{
    uint64_t ring;
    XHCITest x;

    if (!xhci_test_supported("usb-kbd")) {
        return;
    }

    xhci_test_start(&x, "-device usb-kbd");
    ring = xhci_configure_ep(&x, 3, EP_TYPE_ISOCH_IN, 0, 8);

    xhci_write_trb(&x, ring, xhci_alloc_page(&x), 8,
                   TRB_TYPE(TR_ISOCH) | TRB_TR_SIA | TRB_TR_IOC | TRB_C);
    xhci_writel(&x, x.doorbell + 4 * x.slot, 3);
    qtest_clock_step(x.qts, 2 * XHCI_MICROFRAME_NS);
    xhci_writel(&x, x.doorbell + 4 * x.slot, 3);

    g_assert_false(xhci_next_event(&x, NULL, NULL));
    g_assert_cmphex(xhci_readl(&x, x.oper + XHCI_USBSTS) &
                    (USBSTS_HCH | USBSTS_HCE), ==, 0);

    xhci_test_end(&x);
}

/*
 * With 64-byte contexts (HCCPARAMS1.CSZ) every context entry, input and
 * output alike, is 64 bytes apart. Run the commands that read or write
 * contexts and check that the controller uses those offsets only.
 */
static void test_xhci_context_size_64(void)
{
    const uint32_t junk = 0xdeadbeef;
    uint64_t ring, ep3, deq;
    uint32_t status, control;
    unsigned int i;
    XHCITest x;

    if (!xhci_test_supported("usb-kbd")) {
        return;
    }

    xhci_test_init_opts(&x, ",context-size=64", 1, "-device usb-kbd");
    g_assert_cmpuint(x.ctx_size, ==, 64);
    /* where 32-byte contexts would have the slot context */
    qtest_writel(x.qts, x.input_ctx + 0x20, junk);
    xhci_command(&x, x.input_ctx,
                 TRB_TYPE(CR_ADDRESS_DEVICE) | (x.slot << 24));
    /* slot context: Addressed (2) with the slot's USB address */
    g_assert_cmphex(qtest_readl(x.qts, x.output_ctx + 0x0c), ==,
                    (2 << 27) | x.slot);
    /* ep0 context: Running, max packet size 64 */
    g_assert_cmphex(qtest_readl(x.qts, xhci_ctx(&x, x.output_ctx, 1)) & 7,
                    ==, 1);
    g_assert_cmphex(qtest_readl(x.qts, xhci_ctx(&x, x.output_ctx, 1) + 4)
                    >> 16, ==, 64);
    /* the upper halves are reserved and stay untouched */
    for (i = 0x20; i < 0x40; i += 4) {
        g_assert_cmphex(qtest_readl(x.qts, x.output_ctx + i), ==, 0);
        g_assert_cmphex(qtest_readl(x.qts, x.output_ctx + 0x40 + i), ==, 0);
    }

    /* Evaluate Context: ep0 max packet size 8 */
    qtest_memset(x.qts, x.input_ctx, 0, 0x1000);
    qtest_writel(x.qts, x.input_ctx + 0x04, 0x2);
    qtest_writel(x.qts, xhci_ctx(&x, x.input_ctx, 2) + 4,
                 (8 << 16) | (EP_TYPE_CONTROL << 3));
    qtest_writel(x.qts, x.input_ctx + 0x40 + 4, junk);
    xhci_command(&x, x.input_ctx,
                 TRB_TYPE(CR_EVALUATE_CONTEXT) | (x.slot << 24));
    g_assert_cmphex(qtest_readl(x.qts, xhci_ctx(&x, x.output_ctx, 1) + 4)
                    >> 16, ==, 8);

    /* Configure Endpoint: the keyboard's interrupt IN endpoint */
    ring = xhci_configure_ep(&x, 3, EP_TYPE_INTR_IN, 3, 8);
    ep3 = xhci_ctx(&x, x.output_ctx, 3);
    g_assert_cmphex(qtest_readl(x.qts, ep3) & 7, ==, 1);
    g_assert_cmphex(qtest_readl(x.qts, ep3 + 4), ==,
                    (8 << 16) | (EP_TYPE_INTR_IN << 3));
    g_assert_cmphex(qtest_readq(x.qts, ep3 + 8), ==, ring | 1);
    /* Configured (3), three context entries */
    g_assert_cmphex(qtest_readl(x.qts, x.output_ctx + 0x0c) >> 27, ==, 3);
    g_assert_cmphex(qtest_readl(x.qts, x.output_ctx) >> 27, ==, 3);
    /* nothing at the 32-byte offset of ep 3 */
    g_assert_cmphex(qtest_readl(x.qts, x.output_ctx + 0x20 * 3 + 4), ==, 0);

    /* a key press travels through the endpoint */
    qtest_qmp_assert_success(x.qts,
        "{'execute': 'input-send-event', 'arguments': {'events': ["
        "{'type': 'key', 'data': {'down': true, "
        "'key': {'type': 'qcode', 'data': 'a'}}}]}}");
    xhci_write_trb(&x, ring, xhci_alloc_page(&x), 8,
                   TRB_TYPE(TR_NORMAL) | TRB_TR_IOC | TRB_C);
    xhci_writel(&x, x.doorbell + 4 * x.slot, 3);
    qtest_clock_step(x.qts, 64 * XHCI_MICROFRAME_NS);
    g_assert_true(xhci_next_event(&x, &status, &control));
    g_assert_cmpuint(TRB_GET_TYPE(control), ==, ER_TRANSFER);
    g_assert_cmpuint(TRB_GET_CCODE(status), ==, CC_SUCCESS);

    /* Stop Endpoint: Stopped (3), dequeue pointer after the TD */
    xhci_command(&x, 0, TRB_TYPE(CR_STOP_ENDPOINT) | (x.slot << 24) |
                 (3 << 16));
    g_assert_cmphex(qtest_readl(x.qts, ep3) & 7, ==, 3);
    g_assert_cmphex(qtest_readq(x.qts, ep3 + 8), ==, (ring + 16) | 1);

    /* Set TR Dequeue Pointer */
    deq = xhci_alloc_page(&x);
    xhci_command(&x, deq | 1, TRB_TYPE(CR_SET_TR_DEQUEUE) | (x.slot << 24) |
                 (3 << 16));
    g_assert_cmphex(qtest_readq(x.qts, ep3 + 8), ==, deq | 1);
    g_assert_cmphex(qtest_readl(x.qts, ep3) & 7, ==, 3);

    g_assert_cmphex(xhci_readl(&x, x.oper + XHCI_USBSTS) &
                    (USBSTS_HCH | USBSTS_HCE), ==, 0);
    xhci_test_end(&x);
}

/*
 * HCSPARAMS2.ERST Max lets the guest split the event ring into segments.
 * Events go through all of them in table order, and the cycle bit flips
 * after the last one.
 */
static void test_xhci_event_ring_segments(void)
{
    uint32_t status, control;
    unsigned int i;
    XHCITest x;

    if (!xhci_test_supported("usb-kbd")) {
        return;
    }

    xhci_test_init_opts(&x, ",hcsparams2=0x2f", 3, "-device usb-kbd");
    g_assert_cmphex(xhci_readl(&x, 0x08), ==, 0x2f);
    /* more events than the three segments hold */
    for (i = 0; i < 3 * x.er_seg_trbs + 5; i++) {
        g_assert_cmpuint(x.cmd_idx, <, XHCI_RING_TRBS);
        xhci_write_trb(&x, x.cmd_ring + 16 * x.cmd_idx++, 0, 0,
                       TRB_TYPE(CR_NOOP) | TRB_C);
        xhci_writel(&x, x.doorbell, 0);
        g_assert_true(xhci_next_event(&x, &status, &control));
        g_assert_cmpuint(TRB_GET_TYPE(control), ==, ER_COMMAND_COMPLETE);
        g_assert_cmpuint(TRB_GET_CCODE(status), ==, CC_SUCCESS);
    }
    g_assert_false(x.event_ccs);
    g_assert_cmphex(xhci_readl(&x, x.oper + XHCI_USBSTS) & USBSTS_HCE, ==, 0);
    xhci_test_end(&x);
}

/*
 * The optional HCCPARAMS1 capabilities, as the Raspberry Pi 5's RP1 xHCs
 * report them, and what they make the controller do.
 */
static void test_xhci_capabilities(void)
{
    uint32_t status, control, portsc;
    XHCITest x;

    if (!xhci_test_supported("usb-kbd")) {
        return;
    }

    /* without them: Set Latency Tolerance Value is not a command */
    xhci_test_init(&x, "-device usb-kbd");
    g_assert_cmphex(xhci_readl(&x, XHCI_HCCPARAMS1), ==, 0x00087001);
    g_assert_cmphex(xhci_readl(&x, 0x20), ==, 0x02000402);
    g_assert_cmpuint(xhci_submit_command(&x, 0,
                                         TRB_TYPE(CR_SET_LATENCY_TOLERANCE),
                                         NULL), ==, CC_TRB_ERROR);
    xhci_test_end(&x);

    xhci_test_init_opts(&x, ",context-size=64,port-power-control=on,"
                        "light-reset=on,latency-tolerance=on,"
                        "stopped-short-packet=on,stopped-edtla=on,"
                        "contiguous-frame-id=on,max-psa-size=15,xecp=0x900",
                        1, "-device usb-kbd");
    g_assert_cmphex(xhci_readl(&x, XHCI_HCCPARAMS1), ==, 0x0240fe6d);
    /* the extended capabilities moved to xECP */
    g_assert_cmphex(xhci_readl(&x, 0x20), ==, 0);
    g_assert_cmphex(xhci_readl(&x, 0x900), ==, 0x02000402);
    g_assert_cmphex(xhci_readl(&x, 0x910), ==, 0x03000002);

    /* LTC */
    g_assert_cmpuint(xhci_submit_command(&x, 0,
                                         TRB_TYPE(CR_SET_LATENCY_TOLERANCE),
                                         NULL), ==, CC_SUCCESS);

    /* PPC: switching the port off disconnects the keyboard */
    portsc = xhci_readl(&x, x.oper + XHCI_PORTSC(x.port));
    g_assert_cmphex(portsc & (PORTSC_PP | PORTSC_CCS | PORTSC_PED), ==,
                    PORTSC_PP | PORTSC_CCS | PORTSC_PED);
    xhci_writel(&x, x.oper + XHCI_PORTSC(x.port), PORTSC_PP | PORTSC_CSC);
    xhci_writel(&x, x.oper + XHCI_PORTSC(x.port), 0);
    portsc = xhci_readl(&x, x.oper + XHCI_PORTSC(x.port));
    g_assert_cmphex(portsc & (PORTSC_PP | PORTSC_CCS | PORTSC_PED |
                              PORTSC_CSC), ==, PORTSC_CSC);
    g_assert_true(xhci_next_event(&x, NULL, &control));
    g_assert_cmpuint(TRB_GET_TYPE(control), ==, ER_PORT_STATUS_CHANGE);
    xhci_writel(&x, x.oper + XHCI_PORTSC(x.port), PORTSC_CSC);
    /* and back on, it is there again */
    xhci_writel(&x, x.oper + XHCI_PORTSC(x.port), PORTSC_PP);
    portsc = xhci_readl(&x, x.oper + XHCI_PORTSC(x.port));
    g_assert_cmphex(portsc & (PORTSC_PP | PORTSC_CCS | PORTSC_CSC), ==,
                    PORTSC_PP | PORTSC_CCS | PORTSC_CSC);
    g_assert_true(xhci_next_event(&x, &status, &control));
    g_assert_cmpuint(TRB_GET_TYPE(control), ==, ER_PORT_STATUS_CHANGE);

    /* LHRC: a light reset keeps the ports */
    xhci_writel(&x, x.oper + XHCI_PORTSC(x.port), PORTSC_PP | PORTSC_PR);
    g_assert_true(xhci_readl(&x, x.oper + XHCI_PORTSC(x.port)) & PORTSC_PED);
    xhci_writel(&x, x.oper + XHCI_USBCMD, 0);
    g_assert_true(xhci_readl(&x, x.oper + XHCI_USBSTS) & USBSTS_HCH);
    xhci_writel(&x, x.oper + XHCI_USBCMD, USBCMD_LHCRST);
    g_assert_false(xhci_readl(&x, x.oper + XHCI_USBCMD) & USBCMD_LHCRST);
    g_assert_cmphex(xhci_readl(&x, x.oper + XHCI_DCBAAP), ==, 0);
    portsc = xhci_readl(&x, x.oper + XHCI_PORTSC(x.port));
    g_assert_cmphex(portsc & (PORTSC_PP | PORTSC_CCS | PORTSC_PED), ==,
                    PORTSC_PP | PORTSC_CCS | PORTSC_PED);
    /* a full one does not */
    xhci_writel(&x, x.oper + XHCI_USBCMD, USBCMD_HCRST);
    portsc = xhci_readl(&x, x.oper + XHCI_PORTSC(x.port));
    g_assert_cmphex(portsc & (PORTSC_PP | PORTSC_CCS | PORTSC_PED), ==,
                    PORTSC_PP | PORTSC_CCS);
    xhci_test_end(&x);
}

int main(int argc, char **argv)
{
    int ret;

    g_test_init(&argc, &argv, NULL);

    qtest_add_func("/xhci/pci/hotplug", test_xhci_hotplug);
    qtest_add_func("/xhci/pci/unplug/finalize", test_xhci_unplug_finalize);
    if (qtest_has_device("usb-uas")) {
        qtest_add_func("/xhci/pci/hotplug/usb-uas", test_usb_uas_hotplug);
    }
    if (qtest_has_device("usb-ccid")) {
        qtest_add_func("/xhci/pci/hotplug/usb-ccid", test_usb_ccid_hotplug);
    }
    qtest_add_func("/xhci/pci/address-device/dcbaa-read-error",
                   test_xhci_address_device_dcbaa_read_error);
    qtest_add_func("/xhci/pci/isoch/mfindex-32bit",
                   test_xhci_isoch_mfindex_32bit);
    qtest_add_func("/xhci/pci/intr/mfindex-32bit",
                   test_xhci_intr_mfindex_32bit);
    qtest_add_func("/xhci/pci/isoch/ep-type-mismatch",
                   test_xhci_isoch_ep_type_mismatch);
    qtest_add_func("/xhci/pci/context-size-64", test_xhci_context_size_64);
    qtest_add_func("/xhci/pci/event-ring-segments",
                   test_xhci_event_ring_segments);
    qtest_add_func("/xhci/pci/capabilities", test_xhci_capabilities);

    qtest_start("-device nec-usb-xhci,id=xhci"
                " -drive id=drive0,if=none,file=null-co://,"
                "file.read-zeroes=on,format=raw");
    ret = g_test_run();
    qtest_end();

    return ret;
}
