// SPDX-License-Identifier: GPL-2.0-only
/*
 * Read-only DMA placement sweep for a UFS (or any) block device.
 *
 * Bring-up test for the Galaxy S22 (Exynos 2200), whose UFS host reports
 * system bus fatal errors (IS.SBFES) under heavy buffered I/O but not under
 * long O_DIRECT reads into one reused buffer. User space cannot choose where
 * its buffers sit in physical memory; this module can. It holds a set of
 * pages from the chosen part of RAM, sorts them by physical address and reads
 * consecutive sectors of a read-only block device into them, so that a
 * failing read names a narrow physical range. A second pass reads the same
 * sectors into the pages in the opposite order and compares checksums, which
 * catches data that arrives wrong without an error.
 *
 * It only ever submits REQ_OP_READ bios and refuses a device that is not
 * read-only (require_ro=0 overrides that). The test runs inside insmod;
 * it returns 0 when every read succeeded and matched, -EIO otherwise.
 *
 * A system bus fatal error makes the UFS core reset the host and requeue the
 * request, so the read usually still succeeds. Each read therefore also
 * notes the host's fatal error count (ufs_stats UFS_EVT_FATAL_ERR) before
 * and after, and the summary gives, per 16 MiB of physical memory, how many
 * reads met one. phys_min/phys_max restrict the buffers to a range.
 *
 *   insmod ufs-exynos-dmatest.ko dev=/dev/sda30 zone=low phys_min=0xb6000000
 */

#include <linux/bio.h>
#include <linux/blkdev.h>
#include <linux/crc32.h>
#include <linux/file.h>
#include <linux/highmem.h>
#include <linux/ktime.h>
#include <linux/mm.h>
#include <linux/module.h>
#include <linux/sched/signal.h>
#include <linux/sizes.h>
#include <linux/slab.h>
#include <linux/sort.h>
#include <linux/vmalloc.h>
#include <scsi/scsi_device.h>
#include <scsi/scsi_host.h>
#include <ufs/ufshcd.h>

static char *dev;
module_param(dev, charp, 0444);
MODULE_PARM_DESC(dev, "Block device to read, e.g. /dev/disk/by-partlabel/super");

static char *zone = "any";
module_param(zone, charp, 0444);
MODULE_PARM_DESC(zone, "Where the buffers sit: low (below 4 GiB), high (at or above 4 GiB) or any");

static unsigned int mb = 256;
module_param(mb, uint, 0444);
MODULE_PARM_DESC(mb, "Buffer memory to hold, in MiB");

static unsigned int passes = 2;
module_param(passes, uint, 0444);
MODULE_PARM_DESC(passes, "Passes over the buffers; later passes reverse the page order and compare checksums");

static unsigned int bio_kb = 256;
module_param(bio_kb, uint, 0444);
MODULE_PARM_DESC(bio_kb, "Size of each read, in KiB (4..1024)");

static unsigned int offset_mb;
module_param(offset_mb, uint, 0444);
MODULE_PARM_DESC(offset_mb, "Where in the device to start reading, in MiB");

static unsigned int min_free_mb = 768;
module_param(min_free_mb, uint, 0444);
MODULE_PARM_DESC(min_free_mb, "Leave at least this much memory available, in MiB");

static bool stop_on_error = true;
module_param(stop_on_error, bool, 0444);
MODULE_PARM_DESC(stop_on_error, "Stop at the first failed read");

static unsigned long long phys_min;
module_param(phys_min, ullong, 0444);
MODULE_PARM_DESC(phys_min, "Only use buffers at or above this physical address");

static unsigned long long phys_max;
module_param(phys_max, ullong, 0444);
MODULE_PARM_DESC(phys_max, "Only use buffers below this physical address (0: no limit)");

static unsigned int slow_ms = 100;
module_param(slow_ms, uint, 0444);
MODULE_PARM_DESC(slow_ms, "Report reads that take longer than this, in ms (host resets and retries)");

static bool require_ro = true;
module_param(require_ro, bool, 0444);
MODULE_PARM_DESC(require_ro, "Refuse a block device that is not read-only");

enum dmatest_zone { DMATEST_ANY, DMATEST_LOW, DMATEST_HIGH };

struct dmatest {
	struct block_device *bdev;
	struct page **pages;
	unsigned int npages;
	unsigned int per_bio;
	unsigned int nchunks;
	u32 *crc;
	sector_t start, end;	/* sectors read: [start, end) */
	unsigned int errors, mismatches;
	/* The UFS host behind the device, for its fatal error count */
	struct ufs_hba *hba;
	unsigned int sbfes_chunks, slow_chunks;
	/* Per 16 MiB of physical address space: chunks read, with SBFES, slow */
	struct dmatest_bucket {
		u32 chunks, sbfes, slow, max_ms;
	} *bucket;
	unsigned int nbuckets;
};

#define DMATEST_BUCKET_SHIFT	24

static int dmatest_cmp_pfn(const void *a, const void *b)
{
	unsigned long pa = page_to_pfn(*(struct page * const *)a);
	unsigned long pb = page_to_pfn(*(struct page * const *)b);

	return pa < pb ? -1 : pa > pb;
}

static bool dmatest_wanted(struct page *page, enum dmatest_zone z)
{
	phys_addr_t pa = page_to_phys(page);

	if (pa < phys_min || (phys_max && pa + PAGE_SIZE > phys_max))
		return false;

	switch (z) {
	case DMATEST_LOW:
		return pa + PAGE_SIZE <= SZ_4G;
	case DMATEST_HIGH:
		return pa >= SZ_4G;
	default:
		return true;
	}
}

/* Hold up to @want pages from the requested part of RAM, sorted by address */
static int dmatest_alloc(struct dmatest *t, unsigned int want, enum dmatest_zone z)
{
	gfp_t gfp = GFP_KERNEL | __GFP_NOWARN | __GFP_NORETRY;
	unsigned long tries = 8UL * want + 65536;
	unsigned long n = 0;
	LIST_HEAD(rejected);
	struct page *page, *tmp;

	if (z == DMATEST_LOW)
		gfp |= GFP_DMA;

	t->pages = kvmalloc_array(want, sizeof(*t->pages), GFP_KERNEL);
	if (!t->pages)
		return -ENOMEM;

	while (t->npages < want && tries--) {
		if (fatal_signal_pending(current))
			break;
		/* Rejected pages are held too: stop before memory runs short */
		if (!(++n % 4096) &&
		    si_mem_available() < ((long)min_free_mb << (20 - PAGE_SHIFT)))
			break;
		page = alloc_page(gfp);
		if (!page)
			break;
		if (dmatest_wanted(page, z))
			t->pages[t->npages++] = page;
		else
			list_add(&page->lru, &rejected);
	}
	list_for_each_entry_safe(page, tmp, &rejected, lru) {
		list_del(&page->lru);
		__free_page(page);
	}

	if (!t->npages)
		return -ENOMEM;
	sort(t->pages, t->npages, sizeof(*t->pages), dmatest_cmp_pfn, NULL);
	return 0;
}

static void dmatest_free(struct dmatest *t)
{
	unsigned int i;

	for (i = 0; i < t->npages; i++)
		__free_page(t->pages[i]);
	kvfree(t->pages);
	kvfree(t->crc);
	kvfree(t->bucket);
}

/* The page that buffer @i of chunk @c uses in pass @pass */
static struct page *dmatest_page(struct dmatest *t, unsigned int pass,
				 unsigned int c, unsigned int i)
{
	unsigned int idx = c * t->per_bio + i;

	return t->pages[(pass & 1) ? t->npages - 1 - idx : idx];
}

static void dmatest_log_chunk(struct dmatest *t, unsigned int pass,
			      unsigned int c, sector_t sector, const char *what,
			      int err)
{
	phys_addr_t lo = ~(phys_addr_t)0, hi = 0;
	unsigned int i, high = 0;

	for (i = 0; i < t->per_bio; i++) {
		phys_addr_t pa = page_to_phys(dmatest_page(t, pass, c, i));

		lo = min(lo, pa);
		hi = max(hi, pa + PAGE_SIZE);
		if (pa >= SZ_4G)
			high++;
	}
	pr_err("ufs-dmatest: pass %u chunk %u: %s (%d): sectors %llu+%u, buffers in [%pa-%pa), %u of %u above 4G\n",
	       pass, c, what, err, (unsigned long long)sector,
	       t->per_bio << (PAGE_SHIFT - SECTOR_SHIFT), &lo, &hi, high,
	       t->per_bio);
	for (i = 0; i < t->per_bio; i++) {
		phys_addr_t pa = page_to_phys(dmatest_page(t, pass, c, i));

		pr_err("ufs-dmatest:   buffer %2u at %pa\n", i, &pa);
	}
}

static u64 dmatest_fatal_count(struct dmatest *t)
{
	return t->hba ? READ_ONCE(t->hba->ufs_stats.event[UFS_EVT_FATAL_ERR].cnt) : 0;
}

/* Read @c's sectors into the pages pass @pass uses for it; checksum them */
static int dmatest_read_chunk(struct dmatest *t, unsigned int pass,
			      unsigned int c, sector_t sector, u32 *crcp)
{
	struct bio *bio;
	unsigned int i;
	u32 crc = ~0U;
	int ret;

	bio = bio_alloc(t->bdev, t->per_bio, REQ_OP_READ, GFP_KERNEL);
	bio->bi_iter.bi_sector = sector;
	for (i = 0; i < t->per_bio; i++) {
		struct page *p = dmatest_page(t, pass, c, i);

		/* A pattern, so that a read that writes nothing shows */
		memset_page(p, 0, 0xa5, PAGE_SIZE);
		__bio_add_page(bio, p, PAGE_SIZE, 0);
	}
	ret = submit_bio_wait(bio);
	bio_put(bio);
	if (ret)
		return ret;

	for (i = 0; i < t->per_bio; i++) {
		void *va = kmap_local_page(dmatest_page(t, pass, c, i));

		crc = crc32_le(crc, va, PAGE_SIZE);
		kunmap_local(va);
	}
	*crcp = crc;
	return 0;
}

static void dmatest_account(struct dmatest *t, unsigned int pass,
			    unsigned int c, bool sbfes, u32 ms)
{
	phys_addr_t lo = page_to_phys(dmatest_page(t, pass, c, 0));
	unsigned int i;

	for (i = 1; i < t->per_bio; i++)
		lo = min(lo, page_to_phys(dmatest_page(t, pass, c, i)));
	i = lo >> DMATEST_BUCKET_SHIFT;
	if (!t->bucket || i >= t->nbuckets)
		return;
	t->bucket[i].chunks++;
	if (sbfes)
		t->bucket[i].sbfes++;
	if (ms > slow_ms)
		t->bucket[i].slow++;
	t->bucket[i].max_ms = max(t->bucket[i].max_ms, ms);
}

static int dmatest_pass(struct dmatest *t, unsigned int pass)
{
	sector_t sector = t->start;
	unsigned int c;
	u64 bytes = 0;
	ktime_t t0 = ktime_get();

	for (c = 0; c < t->nchunks; c++) {
		u64 f0 = dmatest_fatal_count(t), nf;
		ktime_t c0 = ktime_get();
		u32 crc = 0, ms;
		int ret;

		if (fatal_signal_pending(current))
			return -EINTR;

		ret = dmatest_read_chunk(t, pass, c, sector, &crc);
		ms = ktime_ms_delta(ktime_get(), c0);
		nf = dmatest_fatal_count(t) - f0;
		dmatest_account(t, pass, c, nf, ms);
		if (nf || ms > slow_ms) {
			if (nf)
				t->sbfes_chunks++;
			else
				t->slow_chunks++;
			/* The first few in full, then a line each */
			if (t->sbfes_chunks + t->slow_chunks <= 4) {
				dmatest_log_chunk(t, pass, c, sector,
						  nf ? "HOST FATAL ERRORS" : "SLOW", (int)nf);
			} else {
				phys_addr_t pa = page_to_phys(dmatest_page(t, pass, c, 0));

				pr_err("ufs-dmatest: pass %u chunk %u: %llu fatal errors, %u ms, first buffer %pa\n",
				       pass, c, nf, ms, &pa);
			}
		}

		if (ret) {
			t->errors++;
			dmatest_log_chunk(t, pass, c, sector, "READ ERROR", ret);
			if (stop_on_error)
				return ret;
		} else if (pass == 0) {
			t->crc[c] = crc;
			bytes += (u64)t->per_bio << PAGE_SHIFT;
		} else {
			if (t->crc[c] != crc) {
				u32 again = 0;
				int r2;

				t->mismatches++;
				dmatest_log_chunk(t, pass, c, sector,
						  "DATA MISMATCH", 0);
				/* Which pass was wrong: read once more into pass 0's pages */
				r2 = dmatest_read_chunk(t, 0, c, sector, &again);
				pr_err("ufs-dmatest: pass %u chunk %u: crc pass 0 %08x, pass %u %08x, re-read into pass 0 buffers %08x (%d): %s\n",
				       pass, c, t->crc[c], pass, crc, again, r2,
				       r2 ? "re-read failed" :
				       again == t->crc[c] ? "THIS pass got wrong data" :
				       again == crc ? "PASS 0 got wrong data" :
				       "all three differ");
				if (stop_on_error)
					return -EIO;
			}
			bytes += (u64)t->per_bio << PAGE_SHIFT;
		}

		sector += t->per_bio << (PAGE_SHIFT - SECTOR_SHIFT);
		if (sector >= t->end)
			sector = t->start;
		cond_resched();
	}

	pr_info("ufs-dmatest: pass %u: %llu MiB in %lld ms, %u errors, %u mismatches, %u chunks with host fatal errors, %u slow\n",
		pass, bytes >> 20, ktime_ms_delta(ktime_get(), t0), t->errors,
		t->mismatches, t->sbfes_chunks, t->slow_chunks);
	return 0;
}

/* Chunks per 16 MiB of physical memory, with host fatal errors and slow ones */
static void dmatest_bucket_report(struct dmatest *t)
{
	unsigned int i;

	if (!t->bucket)
		return;
	for (i = 0; i < t->nbuckets; i++) {
		const struct dmatest_bucket *b = &t->bucket[i];

		if (!b->chunks)
			continue;
		pr_info("ufs-dmatest: region [%#011llx +16M): %u chunks, %u with host fatal errors, %u slow, max %u ms%s\n",
			(u64)i << DMATEST_BUCKET_SHIFT, b->chunks, b->sbfes,
			b->slow, b->max_ms, b->sbfes ? "  <<<" : "");
	}
}

static void dmatest_histogram(struct dmatest *t)
{
	/* Pages per 512 MiB of physical address space, 0..64 GiB */
	static unsigned int bucket[128];
	unsigned int i;

	memset(bucket, 0, sizeof(bucket));
	for (i = 0; i < t->npages; i++) {
		u64 b = page_to_phys(t->pages[i]) >> 29;

		if (b < ARRAY_SIZE(bucket))
			bucket[b]++;
	}
	for (i = 0; i < ARRAY_SIZE(bucket); i++)
		if (bucket[i])
			pr_info("ufs-dmatest:   [%#011llx-%#011llx): %u pages\n",
				(u64)i << 29, (u64)(i + 1) << 29, bucket[i]);
}

/*
 * The UFS host behind @bdev, if the disk is a SCSI disk on ufshcd: its fatal
 * error count tells which read met a system bus fatal error even when the
 * SCSI layer retried it to success.
 */
static struct ufs_hba *dmatest_find_hba(struct block_device *bdev)
{
	struct scsi_device *sdev = bdev->bd_disk->queue->queuedata;

	if (strncmp(bdev->bd_disk->disk_name, "sd", 2) || !sdev ||
	    !sdev->host || !sdev->host->hostt->proc_name ||
	    strcmp(sdev->host->hostt->proc_name, UFSHCD))
		return NULL;
	return shost_priv(sdev->host);
}

static int __init dmatest_init(void)
{
	struct dmatest t = { };
	enum dmatest_zone z;
	struct file *f;
	long avail_mb;
	unsigned int want_mb, pass;
	phys_addr_t lo, hi;
	sector_t nr;
	int ret;

	if (!dev) {
		pr_err("ufs-dmatest: dev= is required\n");
		return -EINVAL;
	}
	if (!strcmp(zone, "low"))
		z = DMATEST_LOW;
	else if (!strcmp(zone, "high"))
		z = DMATEST_HIGH;
	else if (!strcmp(zone, "any"))
		z = DMATEST_ANY;
	else
		return -EINVAL;
	bio_kb = clamp(bio_kb, 4U, 1024U);
	t.per_bio = bio_kb >> (PAGE_SHIFT - 10);

	f = bdev_file_open_by_path(dev, BLK_OPEN_READ, NULL, NULL);
	if (IS_ERR(f)) {
		pr_err("ufs-dmatest: cannot open %s: %ld\n", dev, PTR_ERR(f));
		return PTR_ERR(f);
	}
	t.bdev = file_bdev(f);
	if (require_ro && !bdev_read_only(t.bdev)) {
		pr_err("ufs-dmatest: %s is writable; make it read-only first (blockdev --setro)\n",
		       dev);
		ret = -EPERM;
		goto out_put;
	}

	t.hba = dmatest_find_hba(t.bdev);
	if (!t.hba)
		pr_warn("ufs-dmatest: %s is not on a UFS host: no fatal error attribution\n",
			dev);

	nr = bdev_nr_sectors(t.bdev);
	t.start = (sector_t)offset_mb << (20 - SECTOR_SHIFT);
	if (t.start >= nr)
		t.start = 0;
	t.end = nr;

	avail_mb = si_mem_available() >> (20 - PAGE_SHIFT);
	want_mb = mb;
	if (avail_mb - (long)min_free_mb < (long)want_mb)
		want_mb = max_t(long, avail_mb - (long)min_free_mb, 0);
	if (want_mb < 4) {
		pr_err("ufs-dmatest: only %ld MiB available, %u MiB to keep free\n",
		       avail_mb, min_free_mb);
		ret = -ENOMEM;
		goto out_put;
	}

	ret = dmatest_alloc(&t, want_mb << (20 - PAGE_SHIFT), z);
	if (ret)
		goto out_free;
	t.nchunks = t.npages / t.per_bio;
	if (!t.nchunks) {
		ret = -ENOMEM;
		goto out_free;
	}
	t.nbuckets = (page_to_phys(t.pages[t.npages - 1]) >> DMATEST_BUCKET_SHIFT) + 1;
	t.bucket = kvcalloc(t.nbuckets, sizeof(*t.bucket), GFP_KERNEL);
	t.crc = kvcalloc(t.nchunks, sizeof(*t.crc), GFP_KERNEL);
	if (!t.crc) {
		ret = -ENOMEM;
		goto out_free;
	}

	lo = page_to_phys(t.pages[0]);
	hi = page_to_phys(t.pages[t.npages - 1]) + PAGE_SIZE;
	pr_info("ufs-dmatest: %s (%s, %llu MiB), zone %s: %u pages (%u MiB of %u asked, %ld available) in [%pa-%pa), %u KiB reads from sector %llu\n",
		dev, bdev_read_only(t.bdev) ? "read-only" : "WRITABLE",
		(unsigned long long)(nr >> (20 - SECTOR_SHIFT)), zone,
		t.npages, t.npages >> (20 - PAGE_SHIFT), mb, avail_mb, &lo, &hi,
		bio_kb, (unsigned long long)t.start);
	if (phys_min || phys_max)
		pr_info("ufs-dmatest: buffers limited to [%#llx-%#llx)\n",
			phys_min, phys_max);
	dmatest_histogram(&t);

	for (pass = 0; pass < max(passes, 1U); pass++) {
		ret = dmatest_pass(&t, pass);
		if (ret)
			break;
	}

	dmatest_bucket_report(&t);
	pr_info("ufs-dmatest: %s: %u errors, %u mismatches, %u chunks with host fatal errors, %u slow%s\n",
		(t.errors || t.mismatches || t.sbfes_chunks || ret) ? "FAIL" : "PASS",
		t.errors, t.mismatches, t.sbfes_chunks, t.slow_chunks,
		ret == -EINTR ? " (interrupted)" : "");
	if (!ret && (t.errors || t.mismatches || t.sbfes_chunks))
		ret = -EIO;

out_free:
	dmatest_free(&t);
out_put:
	fput(f);
	return ret;
}

static void __exit dmatest_exit(void)
{
}

module_init(dmatest_init);
module_exit(dmatest_exit);

MODULE_DESCRIPTION("Read-only DMA placement sweep for UFS bring-up");
MODULE_LICENSE("GPL");
