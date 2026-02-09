
// GPL-2.0
/*
 * pcie_bar1_demo.c
 *
 * PCIe EP demo driver exposing:
 *   - Operation 1 (FPGA -> Host): EP-initiated MRd+MWr copy into two host DMA-coherent buffers,
 *     triggered by programming BAR1 mailbox registers and ringing a doorbell.
 *     Completion is signaled by EP MSI; ISR increments msi_count.
 *   - Operation 2 (Host <-> FPGA): Host BAR1 aperture read/write path (8-byte granular) for
 *     simple MWr + MRd readback tests.
 *
 * ARM/ordering fixes:
 *   - BAR1 is mapped via pci_iomap(); we use explicit wmb() and posted-write flush via ioread32()
 *     after doorbell writes.
 *   - IOCTL_CLEAR_DB clears MB_LEN/MB_DB in-kernel and flushes posted writes.
 *
 * MSI race fix:
 *   - NEW IOCTL_WAIT_MSI_SINCE: userspace supplies a known msi_count value observed BEFORE arming.
 *     Driver waits until msi_count > since. This avoids missing a fast MSI that arrives before
 *     the legacy WAIT_MSI snapshots its internal 'before'.
 */

/*
 * ---------------------------------------------------------------------------
 * Driver structure and key APIs (high-level walkthrough)
 * ---------------------------------------------------------------------------
 *
 * This driver binds to a specific PCIe endpoint (vendor/device IDs) using the
 * Linux PCI core. It exposes a character device (/dev/pcie_bar1_demo) so
 * user-space can:
 *   (1) Trigger an EP-initiated host DMA copy (FPGA->Host) via a BAR1 mailbox,
 *       then wait for MSI completion.
 *   (2) Perform Host<->FPGA BAR1 read/write tests (Host MWr/MRd) to validate
 *       the BAR aperture path.
 *
 * ---------------------------------------------------------------------------
 * Registration path (kernel subsystems used)
 * ---------------------------------------------------------------------------
 * 1) PCI driver registration:
 *      module_pci_driver(demo_driver)
 *    - Registers probe/remove callbacks with the Linux PCI core.
 *
 * 2) probe() (device bring-up):
 *      - pcim_enable_device(): enables the PCIe function.
 *      - pci_set_master(): allows the EP to initiate PCIe transactions.
 *      - dma_set_mask_and_coherent(DMA_BIT_MASK(32)): sets DMA addressability.
 *      - pcim_iomap_regions()/pci_iomap(): maps BAR1 into kernel VA space.
 *      - dma_alloc_coherent(): allocates two DMA-coherent host buffers:
 *          * SRC buffer (pattern-filled by IOCTL_FILL_SRC)
 *          * DST buffer (cleared/read back by IOCTL_CLEAR_DMA/IOCTL_READ_DMA)
 *      - pci_alloc_irq_vectors(PCI_IRQ_MSI): allocates an MSI vector.
 *      - devm_request_irq(): installs the ISR (demo_isr).
 *      - misc_register(): creates /dev/pcie_bar1_demo for user-space.
 *
 * 3) remove() (cleanup):
 *      - misc_deregister(), pci_free_irq_vectors(), dma_free_coherent(),
 *        pci_iounmap().
 *
 * ---------------------------------------------------------------------------
 * MSI handling (completion signalling)
 * ---------------------------------------------------------------------------
 * - The ISR demo_isr() runs when the EP raises an MSI.
 * - It increments atomic64_t msi_count and wakes a waitqueue.
 * - User-space can observe completion via:
 *      IOCTL_WAIT_MSI      (legacy: waits for "count != before")
 *      IOCTL_WAIT_MSI_SINCE (race-free: waits for "count > since")
 *      IOCTL_GET_MSI_COUNT (read the current counter)
 *
 * Why WAIT_MSI_SINCE matters:
 * - Fast endpoints can generate MSI before user-space enters IOCTL_WAIT_MSI.
 * - Legacy WAIT_MSI snapshots 'before' inside the ioctl, so it can miss that
 *   increment and time out even though MSI arrived.
 * - WAIT_MSI_SINCE fixes this by taking 'since' from user-space (captured
 *   before arming) and waiting for a strictly larger counter.
 *
 * ---------------------------------------------------------------------------
 * BAR1 mailbox programming (FPGA->Host DMA trigger)
 * ---------------------------------------------------------------------------
 * - The mailbox is a set of EP-specific registers located inside BAR1:
 *      MB_SRC_LO/HI : host SRC DMA bus address
 *      MB_DST_LO/HI : host DST DMA bus address
 *      MB_LEN       : transfer length (bytes)
 *      MB_DB        : doorbell bits (START/DO_MRD/DO_MWR)
 *
 * - program_mailbox_copy() uses MMIO accessors:
 *      iowrite32() to write mailbox registers.
 *      wmb()       to enforce ordering (important on ARM).
 *      ioread32()  to flush posted writes after ringing MB_DB.
 *
 * - IOCTL_CLEAR_DB provides a safe "re-arm" by clearing MB_LEN and MB_DB in
 *   the kernel and flushing posted writes (avoids user-space ordering issues).
 *
 * ---------------------------------------------------------------------------
 * BAR1 Host<->FPGA read/write window (Operation 2)
 * ---------------------------------------------------------------------------
 * - The driver implements file_operations .read/.write to access a BAR1 RAM
 *   window (PATTERN_OFF..PATTERN_OFF+PATTERN_MAX).
 * - For simplicity and alignment safety, it enforces:
 *      * offset is 8-byte aligned
 *      * length is a multiple of 8
 * - It uses readq/writeq on 64-bit kernels (or readl/writel pairs on 32-bit)
 *   to move 64-bit chunks.
 *
 * ---------------------------------------------------------------------------
 * User-kernel data transfer helpers
 * ---------------------------------------------------------------------------
 * - copy_from_user()/copy_to_user() marshal ioctl payloads and results.
 * - wait_event_interruptible_timeout() implements blocking waits with timeout.
 * - atomic64_read/inc() provides safe MSI counter access across CPUs.
 *
 * ---------------------------------------------------------------------------
 */

#include <linux/module.h>
#include <linux/pci.h>
#include <linux/pci_regs.h>
#include <linux/miscdevice.h>
#include <linux/uaccess.h>
#include <linux/io.h>
#include <linux/dma-mapping.h>
#include <linux/fs.h>
#include <linux/ioctl.h>
#include <linux/interrupt.h>
#include <linux/atomic.h>
#include <linux/wait.h>
#include <linux/jiffies.h>
#include <linux/slab.h>

#define DRV_NAME "pcie_bar1_msi_demo"
#define VENDOR_ID_LATTICE 0x1204
#define DEVICE_ID_TARGET  0x9C25
#define BAR_IDX 1

/* BAR1 plain RAM window used by the demo (must exist in your EP design) */
#define PATTERN_OFF 0x000
#define PATTERN_MAX 4096u

/* Mailbox registers (device-specific offsets in BAR1) */
#define MB_DST_LO 0x300
#define MB_DST_HI 0x304
#define MB_LEN    0x308
#define MB_DB     0x30C
#define MB_SRC_LO 0x310
#define MB_SRC_HI 0x314

#define DMA_BUF_BYTES 4096u

#define IOC_MAGIC 'p'

struct demo_info {
	u32 bar1_len;
	u32 src_addr_lo;
	u32 src_addr_hi;
	u32 dst_addr_lo;
	u32 dst_addr_hi;
	u32 dma_buf_bytes;
	u32 msi_irq;
	u32 reserved;
};

struct dma_read {
	u32 offset;
	u32 length;
	u8 data[256];
};

/* fill src with pattern 0xAAAA0000 + i */
struct fill_req {
	u32 length;
};

/* race-free MSI wait request */
struct wait_req {
	__u64 since;
	__u32 timeout_ms;
	__u32 reserved; /* keep struct size stable on 32/64-bit */
};

#define IOCTL_GET_INFO        _IOR(IOC_MAGIC, 1, struct demo_info)
#define IOCTL_ARM_MAILBOX     _IOW(IOC_MAGIC, 2, __u32) /* length in bytes */
#define IOCTL_CLEAR_DMA       _IO (IOC_MAGIC, 3)
#define IOCTL_READ_DMA        _IOR(IOC_MAGIC, 4, struct dma_read)
#define IOCTL_WAIT_MSI        _IOW(IOC_MAGIC, 5, __u32) /* timeout_ms */
#define IOCTL_GET_MSI_COUNT   _IOR(IOC_MAGIC, 6, __u64)
#define IOCTL_FILL_SRC        _IOW(IOC_MAGIC, 7, struct fill_req)
#define IOCTL_CLEAR_DB        _IO (IOC_MAGIC, 8) /* clear MB_LEN/MB_DB + flush */
#define IOCTL_WAIT_MSI_SINCE  _IOW(IOC_MAGIC, 9, struct wait_req) /* NEW */

static int verbose = 1;
module_param(verbose, int, 0644);
MODULE_PARM_DESC(verbose, "Verbosity: 0=minimal, 1=info, 2=chatty");

struct demo_dev {
	struct pci_dev *pdev;
	void __iomem *bar1;
	resource_size_t bar1_len;

	/* two coherent buffers */
	void *src_cpu;
	dma_addr_t src_handle;
	size_t src_size;
	void *dst_cpu;
	dma_addr_t dst_handle;
	size_t dst_size;

	struct miscdevice misc;

	/* MSI bookkeeping */
	int irq;
	atomic64_t msi_count;
	wait_queue_head_t msi_wq;
};

static struct demo_dev *gdev;

static void dump_msi_cap(struct pci_dev *pdev)
{
	int pos = pci_find_capability(pdev, PCI_CAP_ID_MSI);
	if (pos) {
		u16 ctrl;
		pci_read_config_word(pdev, pos + PCI_MSI_FLAGS, &ctrl);
		dev_info(&pdev->dev,
			"MSI cap: enable=%d, 64bit_cap=%d, per-vector-mask=%d\n",
			!!(ctrl & PCI_MSI_FLAGS_ENABLE),
			!!(ctrl & PCI_MSI_FLAGS_64BIT),
			!!(ctrl & PCI_MSI_FLAGS_MASKBIT));
	}
}

/* ISR: increments msi_count and wakes waiters on MSI */
static irqreturn_t demo_isr(int irq, void *data)
{
	struct demo_dev *d = data;
	atomic64_inc(&d->msi_count);
	wake_up_interruptible(&d->msi_wq);
	if (verbose >= 2)
		dev_info(&d->pdev->dev, "MSI handled, count=%llu\n",
			(unsigned long long)atomic64_read(&d->msi_count));
	return IRQ_HANDLED;
}

/* Program mailbox regs and ring doorbell to start EP MRd+MWr */
static void program_mailbox_copy(struct demo_dev *d, u32 len_bytes)
{
	u32 src_lo = (u32)(d->src_handle & 0xFFFFFFFFu);
	u32 src_hi = (u32)((d->src_handle >> 32) & 0xFFFFFFFFu);
	u32 dst_lo = (u32)(d->dst_handle & 0xFFFFFFFFu);
	u32 dst_hi = (u32)((d->dst_handle >> 32) & 0xFFFFFFFFu);

	/* Program mailbox */
	iowrite32(src_lo, d->bar1 + MB_SRC_LO);
	iowrite32(src_hi, d->bar1 + MB_SRC_HI);
	iowrite32(dst_lo, d->bar1 + MB_DST_LO);
	iowrite32(dst_hi, d->bar1 + MB_DST_HI);
	iowrite32(len_bytes, d->bar1 + MB_LEN);

	/* Ensure mailbox regs visible before doorbell */
	wmb();

	/* MB_DB: bit0 START, bit1 DO_MRD, bit2 DO_MWR */
	iowrite32((1u<<0) | (1u<<1) | (1u<<2), d->bar1 + MB_DB);

	/* Ensure ordering after doorbell */
	wmb();

	/* Posted-write flush to ensure doorbell reaches EP */
	(void)ioread32(d->bar1 + MB_DB);

	if (verbose >= 1) {
		u32 r_src_lo = ioread32(d->bar1 + MB_SRC_LO);
		u32 r_src_hi = ioread32(d->bar1 + MB_SRC_HI);
		u32 r_dst_lo = ioread32(d->bar1 + MB_DST_LO);
		u32 r_dst_hi = ioread32(d->bar1 + MB_DST_HI);
		u32 r_len    = ioread32(d->bar1 + MB_LEN);
		u32 r_db     = ioread32(d->bar1 + MB_DB);
		dev_info(&d->pdev->dev,
			"ARMED: SRC=0x%08x%08x DST=0x%08x%08x LEN=%u DB=0x%08x\n",
			r_src_hi, r_src_lo, r_dst_hi, r_dst_lo, r_len, r_db);
	}
}

/* IOCTL dispatcher for /dev/pcie_bar1_demo */
static long demo_ioctl(struct file *f, unsigned int cmd, unsigned long arg)
{
	struct demo_dev *d = gdev;

	if (!d || !d->bar1)
		return -ENODEV;

	switch (cmd) {
	case IOCTL_GET_INFO: {
		struct demo_info info;
		memset(&info, 0, sizeof(info));
		info.bar1_len = (u32)d->bar1_len;
		info.src_addr_lo = (u32)(d->src_handle & 0xFFFFFFFFu);
		info.src_addr_hi = (u32)((d->src_handle >> 32) & 0xFFFFFFFFu);
		info.dst_addr_lo = (u32)(d->dst_handle & 0xFFFFFFFFu);
		info.dst_addr_hi = (u32)((d->dst_handle >> 32) & 0xFFFFFFFFu);
		info.dma_buf_bytes = (u32)d->dst_size;
		info.msi_irq = (u32)d->irq;
		if (copy_to_user((void __user *)arg, &info, sizeof(info)))
			return -EFAULT;
		return 0;
	}
	case IOCTL_FILL_SRC: {
		struct fill_req r;
		u32 i, words;
		if (copy_from_user(&r, (void __user *)arg, sizeof(r)))
			return -EFAULT;
		if (r.length == 0 || r.length > d->src_size)
			return -EINVAL;
		if (r.length & 0x3)
			return -EINVAL;
		words = r.length / 4;
		for (i = 0; i < words; i++)
			((u32 *)d->src_cpu)[i] = 0xAAAA0000u + i;
		wmb();
		if (verbose >= 2)
			dev_info(&d->pdev->dev, "FILL_SRC: %u bytes\n", r.length);
		return 0;
	}
	case IOCTL_ARM_MAILBOX: {
		u32 len_bytes;
		if (copy_from_user(&len_bytes, (void __user *)arg, sizeof(len_bytes)))
			return -EFAULT;
		if (len_bytes == 0 || len_bytes > d->src_size || len_bytes > d->dst_size)
			return -EINVAL;
		if (len_bytes & 0x3)
			return -EINVAL;
		program_mailbox_copy(d, len_bytes);
		return 0;
	}
	case IOCTL_CLEAR_DMA:
		memset(d->dst_cpu, 0, d->dst_size);
		wmb();
		if (verbose >= 2)
			dev_info(&d->pdev->dev, "CLEAR_DMA: %zu bytes\n", d->dst_size);
		return 0;
	case IOCTL_READ_DMA: {
		struct dma_read req;
		if (copy_from_user(&req, (void __user *)arg, sizeof(req)))
			return -EFAULT;
		if (req.length > sizeof(req.data))
			return -EINVAL;
		if ((size_t)req.offset + (size_t)req.length > d->dst_size)
			return -EINVAL;
		/* Ensure ordering vs. MSI completion */
		dma_rmb();
		memcpy(req.data, (u8 *)d->dst_cpu + req.offset, req.length);
		if (copy_to_user((void __user *)arg, &req, sizeof(req)))
			return -EFAULT;
		return 0;
	}
	case IOCTL_WAIT_MSI: {
		u32 timeout_ms;
		u64 before;
		long tmo;
		if (copy_from_user(&timeout_ms, (void __user *)arg, sizeof(timeout_ms)))
			return -EFAULT;
		before = atomic64_read(&d->msi_count);
		tmo = msecs_to_jiffies(timeout_ms);
		if (tmo <= 0)
			tmo = 1;
		if (!wait_event_interruptible_timeout(
				d->msi_wq,
				atomic64_read(&d->msi_count) != before,
				tmo)) {
			if (verbose >= 1)
				dev_info(&d->pdev->dev,
					"WAIT_MSI: timeout after %u ms (count=%llu)\n",
					timeout_ms,
					(unsigned long long)atomic64_read(&d->msi_count));
			return -ETIMEDOUT;
		}
		if (verbose >= 2)
			dev_info(&d->pdev->dev, "WAIT_MSI: signaled (count=%llu)\n",
				(unsigned long long)atomic64_read(&d->msi_count));
		return 0;
	}
	case IOCTL_WAIT_MSI_SINCE: {
		struct wait_req r;
		long tmo;
		if (copy_from_user(&r, (void __user *)arg, sizeof(r)))
			return -EFAULT;
		tmo = msecs_to_jiffies(r.timeout_ms);
		if (tmo <= 0)
			tmo = 1;
		if (!wait_event_interruptible_timeout(
				d->msi_wq,
				atomic64_read(&d->msi_count) > r.since,
				tmo)) {
			if (verbose >= 1)
				dev_info(&d->pdev->dev,
					"WAIT_MSI_SINCE: timeout after %u ms (since=%llu count=%llu)\n",
					r.timeout_ms,
					(unsigned long long)r.since,
					(unsigned long long)atomic64_read(&d->msi_count));
			return -ETIMEDOUT;
		}
		if (verbose >= 2)
			dev_info(&d->pdev->dev,
				"WAIT_MSI_SINCE: signaled (since=%llu count=%llu)\n",
				(unsigned long long)r.since,
				(unsigned long long)atomic64_read(&d->msi_count));
		return 0;
	}
	case IOCTL_GET_MSI_COUNT: {
		u64 cnt = atomic64_read(&d->msi_count);
		if (copy_to_user((void __user *)arg, &cnt, sizeof(cnt)))
			return -EFAULT;
		return 0;
	}
	case IOCTL_CLEAR_DB: {
		/* Clear mailbox LEN and DB and FLUSH posted writes */
		iowrite32(0, d->bar1 + MB_LEN);
		wmb();
		iowrite32(0, d->bar1 + MB_DB);
		wmb();
		(void)ioread32(d->bar1 + MB_DB);
		if (verbose >= 1) {
			u32 r_len = ioread32(d->bar1 + MB_LEN);
			u32 r_db  = ioread32(d->bar1 + MB_DB);
			dev_info(&d->pdev->dev,
				"CLEAR_DB: MB_LEN=0x%08x MB_DB=0x%08x (flushed)\n",
				r_len, r_db);
		}
		return 0;
	}
	default:
		return -ENOTTY;
	}
}

/* BAR1 read/write paths: Host <-> EP BAR1 RAM window */
/* File .read: host MRd from BAR1 RAM window (8B granularity) */
static ssize_t demo_read(struct file *f, char __user *ubuf, size_t len, loff_t *ppos)
{
	struct demo_dev *d = gdev;
	u8 *kbuf;
	loff_t off;
	size_t i;

	if (!d || !d->bar1)
		return -ENODEV;

	off = *ppos;
	if (off < 0)
		return -EINVAL;
	if (len == 0)
		return 0;
	if (len > PATTERN_MAX)
		return -EINVAL;
	if ((len & 0x7) != 0)
		return -EINVAL;
	if ((off & 0x7) != 0)
		return -EINVAL;
	if (off + len > PATTERN_MAX)
		return -EINVAL;
	if (d->bar1_len < (PATTERN_OFF + PATTERN_MAX))
		return -EINVAL;

	kbuf = kmalloc(len, GFP_KERNEL);
	if (!kbuf)
		return -ENOMEM;

	for (i = 0; i < len; i += 8) {
		u64 v;
#if defined(CONFIG_64BIT)
		v = readq(d->bar1 + PATTERN_OFF + off + i);
#else
		u32 lo = readl(d->bar1 + PATTERN_OFF + off + i);
		u32 hi = readl(d->bar1 + PATTERN_OFF + off + i + 4);
		v = ((u64)hi << 32) | lo;
#endif
		memcpy(&kbuf[i], &v, 8);
	}

	if (copy_to_user(ubuf, kbuf, len)) {
		kfree(kbuf);
		return -EFAULT;
	}

	kfree(kbuf);
	rmb();
	*ppos = off + len;
	return len;
}

/* File .write: host MWr to BAR1 RAM window (8B granularity) */
static ssize_t demo_write(struct file *f, const char __user *ubuf, size_t len, loff_t *ppos)
{
	struct demo_dev *d = gdev;
	u8 *kbuf;
	loff_t off;
	size_t i;

	if (!d || !d->bar1)
		return -ENODEV;

	off = *ppos;
	if (off < 0)
		return -EINVAL;
	if (len == 0)
		return 0;
	if (len > PATTERN_MAX)
		return -EINVAL;
	if ((len & 0x7) != 0)
		return -EINVAL;
	if ((off & 0x7) != 0)
		return -EINVAL;
	if (off + len > PATTERN_MAX)
		return -EINVAL;
	if (d->bar1_len < (PATTERN_OFF + PATTERN_MAX))
		return -EINVAL;

	kbuf = kmalloc(len, GFP_KERNEL);
	if (!kbuf)
		return -ENOMEM;
	if (copy_from_user(kbuf, ubuf, len)) {
		kfree(kbuf);
		return -EFAULT;
	}

	for (i = 0; i < len; i += 8) {
		u64 v;
		memcpy(&v, &kbuf[i], 8);
#if defined(CONFIG_64BIT)
		writeq(v, d->bar1 + PATTERN_OFF + off + i);
#else
		writel((u32)(v & 0xFFFFFFFFu), d->bar1 + PATTERN_OFF + off + i);
		writel((u32)(v >> 32), d->bar1 + PATTERN_OFF + off + i + 4);
#endif
	}

	kfree(kbuf);
	wmb();
	*ppos = off + len;
	return len;
}

static const struct file_operations demo_fops = {
	.owner          = THIS_MODULE,
	.unlocked_ioctl = demo_ioctl,
	.read           = demo_read,
	.write          = demo_write,
	.llseek         = default_llseek,
};

/* PCI probe: enable device, map BAR1, allocate DMA buffers and MSI */
static int demo_probe(struct pci_dev *pdev, const struct pci_device_id *id)
{
	int ret;
	struct demo_dev *d;

	dev_info(&pdev->dev, "probe: begin (%s)\n", DRV_NAME);

	ret = pcim_enable_device(pdev);
	if (ret) {
		dev_err(&pdev->dev, "probe: pcim_enable_device failed: %d\n", ret);
		return ret;
	}
	dev_info(&pdev->dev, "probe: device enabled\n");

	pci_set_master(pdev);
	dev_info(&pdev->dev, "probe: bus mastering enabled\n");

	/* DMA mask: 32-bit for broadest compatibility; bump to 64 if needed */
	ret = dma_set_mask_and_coherent(&pdev->dev, DMA_BIT_MASK(32));
	if (ret) {
		dev_err(&pdev->dev, "probe: dma_set_mask_and_coherent(32-bit) failed: %d\n", ret);
		return ret;
	}
	dev_info(&pdev->dev, "probe: DMA mask set to 32-bit\n");

	ret = pcim_iomap_regions(pdev, BIT(BAR_IDX), DRV_NAME);
	if (ret) {
		dev_err(&pdev->dev, "probe: pcim_iomap_regions(BAR%d) failed: %d\n", BAR_IDX, ret);
		return ret;
	}
	dev_info(&pdev->dev, "probe: BAR%d regions requested\n", BAR_IDX);

	d = devm_kzalloc(&pdev->dev, sizeof(*d), GFP_KERNEL);
	if (!d) {
		dev_err(&pdev->dev, "probe: devm_kzalloc(demo_dev) failed\n");
		return -ENOMEM;
	}
	dev_info(&pdev->dev, "probe: demo_dev allocated\n");

	d->pdev = pdev;
	d->bar1_len = pci_resource_len(pdev, BAR_IDX);
	dev_info(&pdev->dev, "probe: BAR%d length=%llu\n", BAR_IDX,
		(unsigned long long)d->bar1_len);

	/* Map BAR1 */
	d->bar1 = pci_iomap(pdev, BAR_IDX, 0);
	if (!d->bar1) {
		dev_err(&pdev->dev, "probe: pci_iomap(BAR%d) failed\n", BAR_IDX);
		return -ENODEV;
	}
	dev_info(&pdev->dev, "probe: BAR%d mapped\n", BAR_IDX);

	/* allocate two coherent buffers */
	d->src_size = DMA_BUF_BYTES;
	d->dst_size = DMA_BUF_BYTES;
	dev_info(&pdev->dev, "probe: allocating DMA buffers (%u bytes each)\n", DMA_BUF_BYTES);

	d->src_cpu = dma_alloc_coherent(&pdev->dev, d->src_size, &d->src_handle, GFP_KERNEL);
	if (!d->src_cpu) {
		dev_err(&pdev->dev, "probe: dma_alloc_coherent(SRC, %zu) failed\n", d->src_size);
		return -ENOMEM;
	}
	dev_info(&pdev->dev, "probe: SRC coherent DMA allocated (dma=0x%llx)\n",
		(unsigned long long)d->src_handle);

	d->dst_cpu = dma_alloc_coherent(&pdev->dev, d->dst_size, &d->dst_handle, GFP_KERNEL);
	if (!d->dst_cpu) {
		dev_err(&pdev->dev, "probe: dma_alloc_coherent(DST, %zu) failed\n", d->dst_size);
		dma_free_coherent(&pdev->dev, d->src_size, d->src_cpu, d->src_handle);
		return -ENOMEM;
	}
	dev_info(&pdev->dev, "probe: DST coherent DMA allocated (dma=0x%llx)\n",
		(unsigned long long)d->dst_handle);

	memset(d->src_cpu, 0, d->src_size);
	memset(d->dst_cpu, 0, d->dst_size);
	init_waitqueue_head(&d->msi_wq);
	atomic64_set(&d->msi_count, 0);
	d->irq = -1;
	dev_info(&pdev->dev, "probe: DMA buffers init + MSI waitqueue init\n");

	/* Allocate exactly 1 MSI vector (MSI only) */
	ret = pci_alloc_irq_vectors(pdev, 1, 1, PCI_IRQ_MSI);
	if (ret < 0) {
		dev_err(&pdev->dev, "probe: pci_alloc_irq_vectors(MSI) failed: %d\n", ret);
		goto err_dma;
	}
	dev_info(&pdev->dev, "probe: MSI vector allocated\n");

	d->irq = pci_irq_vector(pdev, 0);
	dev_info(&pdev->dev, "probe: MSI irq=%d\n", d->irq);

	ret = devm_request_irq(&pdev->dev, d->irq, demo_isr, 0, DRV_NAME, d);
	if (ret) {
		dev_err(&pdev->dev, "probe: devm_request_irq(%d) failed: %d\n", d->irq, ret);
		goto err_msi;
	}
	dev_info(&pdev->dev, "probe: IRQ handler registered\n");

	/* Expose miscdevice for userspace */
	d->misc.minor = MISC_DYNAMIC_MINOR;
	d->misc.name = "pcie_bar1_demo";
	d->misc.fops = &demo_fops;
	ret = misc_register(&d->misc);
	if (ret) {
		dev_err(&pdev->dev, "probe: misc_register(/dev/%s) failed: %d\n", d->misc.name, ret);
		goto err_msi;
	}
	dev_info(&pdev->dev, "probe: /dev/%s registered\n", d->misc.name);

	pci_set_drvdata(pdev, d);
	gdev = d;
	dump_msi_cap(pdev);
	dev_info(&pdev->dev,
		"probe: OK - BAR1(len=%llu) mapped, SRC DMA=0x%08x%08x DST DMA=0x%08x%08x, MSI irq=%d, /dev/%s\n",
		(unsigned long long)d->bar1_len,
		(u32)(((d->src_handle >> 32) & 0xFFFFFFFFu)), (u32)(d->src_handle & 0xFFFFFFFFu),
		(u32)(((d->dst_handle >> 32) & 0xFFFFFFFFu)), (u32)(d->dst_handle & 0xFFFFFFFFu),
		d->irq,
		d->misc.name);
	return 0;

err_msi:
	pci_free_irq_vectors(pdev);
err_dma:
	if (d->dst_cpu)
		dma_free_coherent(&pdev->dev, d->dst_size, d->dst_cpu, d->dst_handle);
	if (d->src_cpu)
		dma_free_coherent(&pdev->dev, d->src_size, d->src_cpu, d->src_handle);
	dev_err(&pdev->dev, "probe: FAILED - returning %d\n", ret);
	return ret;
}

/* PCI remove: unregister device and free resources */
static void demo_remove(struct pci_dev *pdev)
{
	struct demo_dev *d = pci_get_drvdata(pdev);
	if (d) {
		misc_deregister(&d->misc);
		pci_free_irq_vectors(pdev);
		if (d->dst_cpu)
			dma_free_coherent(&pdev->dev, d->dst_size, d->dst_cpu, d->dst_handle);
		if (d->src_cpu)
			dma_free_coherent(&pdev->dev, d->src_size, d->src_cpu, d->src_handle);
		if (d->bar1)
			pci_iounmap(pdev, d->bar1);
	}
	gdev = NULL;
}

static const struct pci_device_id demo_ids[] = {
	{ PCI_DEVICE(VENDOR_ID_LATTICE, DEVICE_ID_TARGET) },
	{ 0, }
};
MODULE_DEVICE_TABLE(pci, demo_ids);

static struct pci_driver demo_driver = {
	.name     = DRV_NAME,
	.id_table = demo_ids,
	.probe    = demo_probe,
	.remove   = demo_remove,
};

module_pci_driver(demo_driver);

MODULE_LICENSE("GPL");
MODULE_DESCRIPTION("BAR1 mailbox MRd+MWr copy + MSI completion demo + BAR1 read/write window + IOCTL_CLEAR_DB + IOCTL_WAIT_MSI_SINCE");
