// SPDX-License-Identifier: GPL-2.0
/*
 * MMC pstore support based on pstore/zone API
 *
 * This driver provides pstore backend support for MMC devices,
 * allowing kernel crash logs and other pstore data to be stored
 * on MMC/SD storage devices.
 */

#define pr_fmt(fmt) "mmcpstore: " fmt

#include <linux/kernel.h>
#include <linux/module.h>
#include <linux/pstore.h>
#include <linux/pstore_blk.h>
#include <linux/blkdev.h>
#include <linux/slab.h>
#include <linux/fs.h>
#include <linux/file.h>
#include <linux/mmc/mmc.h>
#include <linux/mmc/host.h>
#include <linux/mmc/card.h>
#include <linux/scatterlist.h>
#include <linux/mutex.h>
#include "block.h"
#include "card.h"
#include "core.h"

#define MMC_PSTORE_SECTOR_SIZE	512

/**
 * struct mmcpstore_context - MMC pstore context
 * @dev: pstore device info for registration
 * @card: MMC card associated with this pstore
 * @start_sect: Starting sector for pstore data
 * @size: Total size available for pstore
 * @mutex: Mutex to protect MMC operations
 */
struct mmcpstore_context {
	struct pstore_device_info dev;
	struct mmc_card *card;
	sector_t start_sect;
	sector_t size;
	struct mutex lock;
};

static struct mmcpstore_context *mmcpstore_ctx;

/**
 * mmcpstore_do_request - Perform MMC read/write request
 * @buf: Buffer for data
 * @size: Size of data in bytes
 * @write: true for write, false for read
 * @panic: true if called during panic (polling mode)
 *
 * Returns: 0 on success, negative error on failure
 */
static int mmcpstore_do_request(char *buf, size_t size, loff_t sect_offset,
				bool write, bool panic)
{
	struct mmcpstore_context *cxt = mmcpstore_ctx;
	struct mmc_request mrq = {};
	struct mmc_command cmd = {};
	struct mmc_command stop = {};
	struct mmc_data data = {};
	struct scatterlist sg;
	u32 blocks = size >> 9; /* Convert bytes to 512-byte blocks */
	u32 opcode;
	int ret;

	if (!cxt || !cxt->card)
		return -ENODEV;

	/* Check partition boundaries to prevent GPT corruption */
	if (sect_offset + blocks > (cxt->size >> 9)) {
		pr_err("Request exceeds partition boundary: sect_offset=%lld, blocks=%u, partition_sectors=%llu\n",
		       sect_offset, blocks, cxt->size >> 9);
		return -EINVAL;
	}

	if (size % MMC_PSTORE_SECTOR_SIZE) {
		pr_err("Size must be multiple of %d bytes\n", MMC_PSTORE_SECTOR_SIZE);
		return -EINVAL;
	}

	/* Select appropriate MMC command */
	if (write) {
		opcode = (blocks > 1) ? MMC_WRITE_MULTIPLE_BLOCK : MMC_WRITE_BLOCK;
		data.flags = MMC_DATA_WRITE;
	} else {
		opcode = (blocks > 1) ? MMC_READ_MULTIPLE_BLOCK : MMC_READ_SINGLE_BLOCK;
		data.flags = MMC_DATA_READ;
	}

	/* Setup command */
	cmd.opcode = opcode;
	cmd.arg = cxt->start_sect + sect_offset;
	cmd.flags = MMC_RSP_R1 | MMC_CMD_ADTC;

	/* Setup stop command for multi-block operations */
	if (blocks > 1) {
		stop.opcode = MMC_STOP_TRANSMISSION;
		stop.arg = 0;
		stop.flags = MMC_RSP_R1B | MMC_CMD_AC;
		mrq.stop = &stop;
	}

	/* Setup data */
	data.blksz = MMC_PSTORE_SECTOR_SIZE;
	data.blocks = blocks;
	sg_init_one(&sg, buf, size);
	data.sg = &sg;
	data.sg_len = 1;

	/* Setup request */
	mrq.cmd = &cmd;
	mrq.data = &data;

	/* Set data timeout */
	mmc_set_data_timeout(&data, cxt->card);

	/* Execute request */
	if (!panic) {
		mutex_lock(&cxt->lock);
		mmc_claim_host(cxt->card->host);
	}

	/* 
	 * WARNING: During panic, this may hang if interrupts are disabled!
	 * This is a known limitation - proper fix requires SDHCI polling mode
	 * support which is not currently available in the MMC core.
	 */
	mmc_wait_for_req(cxt->card->host, &mrq);

	if (!panic) {
		mmc_release_host(cxt->card->host);
		mutex_unlock(&cxt->lock);
	}

	/* Check for errors */
	ret = cmd.error;
	if (!ret)
		ret = data.error;
	if (!ret && mrq.stop)
		ret = mrq.stop->error;

	if (ret) {
		pr_err("MMC request failed: cmd_err=%d data_err=%d stop_err=%d\n",
		       cmd.error, data.error, mrq.stop ? mrq.stop->error : 0);
		return ret;
	}

	return 0;
}

/**
 * mmcpstore_read - Read data from MMC device
 * @buf: Buffer to read data into
 * @size: Size of data to read
 * @offset: Offset in bytes from start of pstore area
 *
 * Returns: Number of bytes read on success, negative error on failure
 */
static ssize_t mmcpstore_read(char *buf, size_t size, loff_t offset)
{
	loff_t aligned_offset = offset & ~(SECTOR_SIZE - 1);
	size_t aligned_size = ALIGN(offset + size - aligned_offset, SECTOR_SIZE);
	loff_t sect_offset = aligned_offset >> 9;
	char *temp_buf = NULL;
	int ret;

	/* If already aligned, do direct read */
	if ((offset & (SECTOR_SIZE - 1)) == 0 && (size & (SECTOR_SIZE - 1)) == 0) {
		ret = mmcpstore_do_request(buf, size, sect_offset, false, false);
		if (ret)
			return ret;
		return size;
	}

	/* Need alignment handling - allocate temporary buffer */
	temp_buf = kmalloc(aligned_size, GFP_KERNEL);
	if (!temp_buf)
		return -ENOMEM;

	/* Read aligned data */
	ret = mmcpstore_do_request(temp_buf, aligned_size, sect_offset, false, false);
	if (ret) {
		kfree(temp_buf);
		return ret;
	}

	/* Copy requested portion to output buffer */
	memcpy(buf, temp_buf + (offset - aligned_offset), size);
	kfree(temp_buf);

	return size;
}

/**
 * mmcpstore_write - Write data to MMC device
 * @buf: Buffer containing data to write
 * @size: Size of data to write
 * @offset: Offset in bytes from start of pstore area
 *
 * Returns: Number of bytes written on success, negative error on failure
 */
static ssize_t mmcpstore_write(const char *buf, size_t size, loff_t offset)
{
	loff_t aligned_offset = offset & ~(SECTOR_SIZE - 1);
	size_t aligned_size = ALIGN(offset + size - aligned_offset, SECTOR_SIZE);
	loff_t sect_offset = aligned_offset >> 9;
	char *temp_buf = NULL;
	int ret;

	/* If already aligned, do direct write */
	if ((offset & (SECTOR_SIZE - 1)) == 0 && (size & (SECTOR_SIZE - 1)) == 0) {
		ret = mmcpstore_do_request((char *)buf, size, sect_offset, true, false);
		if (ret)
			return ret;
		return size;
	}

	/* Need alignment handling - allocate temporary buffer */
	temp_buf = kmalloc(aligned_size, GFP_KERNEL);
	if (!temp_buf)
		return -ENOMEM;

	/* For partial sector writes, read existing data first */
	if (offset != aligned_offset || size != aligned_size) {
		ret = mmcpstore_do_request(temp_buf, aligned_size, sect_offset, false, false);
		if (ret) {
			kfree(temp_buf);
			return ret;
		}
	}

	/* Copy new data into aligned buffer */
	memcpy(temp_buf + (offset - aligned_offset), buf, size);

	/* Write aligned data */
	ret = mmcpstore_do_request(temp_buf, aligned_size, sect_offset, true, false);
	kfree(temp_buf);
	
	if (ret)
		return ret;

	return size;
}

/**
 * mmcpstore_erase - Erase data on MMC device
 * @size: Size of data to erase
 * @offset: Offset in bytes from start of pstore area
 *
 * Returns: 0 on success, negative error on failure
 */
static ssize_t mmcpstore_erase(size_t size, loff_t offset)
{
	struct mmcpstore_context *cxt = mmcpstore_ctx;
	sector_t start_sect, nr_sects;
	int ret;

	if (!cxt || !cxt->card)
		return -ENODEV;

	/* Align to sector boundaries for erase operations */
	loff_t aligned_offset = offset & ~(SECTOR_SIZE - 1);
	size_t aligned_size = ALIGN(offset + size - aligned_offset, SECTOR_SIZE);
	
	start_sect = cxt->start_sect + (aligned_offset >> 9);
	nr_sects = aligned_size >> 9;

	mutex_lock(&cxt->lock);
	ret = mmc_erase(cxt->card, start_sect, nr_sects, MMC_ERASE_ARG);
	mutex_unlock(&cxt->lock);

	if (ret) {
		pr_err("MMC erase failed: %d\n", ret);
		return ret;
	}

	return 0;
}

/**
 * mmcpstore_panic_write - Write data during panic (polling mode)
 * @buf: Buffer containing data to write
 * @size: Size of data to write
 * @offset: Offset in bytes from start of pstore area
 *
 * Returns: Number of bytes written on success, negative error on failure
 */
static ssize_t mmcpstore_panic_write(const char *buf, size_t size, loff_t offset)
{
	loff_t sect_offset = offset >> 9;
	int ret;

	/* 
	 * During panic, we can't allocate memory for alignment handling.
	 * If not aligned, we must reject the operation.
	 */
	if ((size & (SECTOR_SIZE - 1)) || (offset & (SECTOR_SIZE - 1))) {
		pr_err("Panic write requires sector alignment (size=%zu, offset=%lld)\n",
		       size, offset);
		return -EINVAL;
	}

	ret = mmcpstore_do_request((char *)buf, size, sect_offset, true, true);
	if (ret)
		return ret;

	return size;
}

/**
 * mmcpstore_register - Register MMC device as pstore backend
 * @card: MMC card to use for pstore
 * @disk_name: Name of the disk device
 */
void mmcpstore_register(struct mmc_card *card, const char *disk_name)
{
	struct mmcpstore_context *cxt;
	struct pstore_blk_config conf;
	struct block_device *bdev;
	int ret;

	pr_info("Attempting to register MMC device '%s' as pstore backend\n", disk_name);

	/* Get pstore configuration */
	ret = pstore_blk_get_config(&conf);
	if (ret || !conf.device[0]) {
		pr_debug("No pstore block device configured (ret=%d, device='%s')\n",
			 ret, conf.device);
		return;
	}

	/* Check if this is the configured device */
	/* conf.device is like "/dev/mmcblk1p8", disk_name is like "mmcblk1" */
	if (!strstr(conf.device, disk_name)) {
		pr_debug("Device %s doesn't match configured device %s\n",
			 disk_name, conf.device);
		return;
	}

	/* Open the block device to get size information */
	struct file *file = filp_open(conf.device, O_RDONLY, 0);
	if (IS_ERR(file)) {
		pr_err("Failed to open device %s: %ld\n",
		       conf.device, PTR_ERR(file));
		return;
	}

	if (!S_ISBLK(file_inode(file)->i_mode)) {
		pr_err("'%s' is not block device!\n", conf.device);
		fput(file);
		return;
	}

	bdev = I_BDEV(file->f_mapping->host);

	/* Allocate context */
	cxt = kzalloc(sizeof(*cxt), GFP_KERNEL);
	if (!cxt) {
		fput(file);
		return;
	}

	/* Initialize context */
	cxt->card = card;
	/* Get partition start offset and size from block device */
	cxt->start_sect = bdev->bd_start_sect;
	cxt->size = bdev_nr_bytes(bdev);
	pr_info("Partition start sector: %llu, size: %llu bytes\n",
		(unsigned long long)cxt->start_sect, cxt->size);
	/* Ensure size is sector-aligned (multiple of 512 bytes) */
	cxt->size &= ~(SECTOR_SIZE - 1);
	pr_info("Aligned partition: start_sect=%llu, size=%llu bytes (%llu sectors)\n",
		(unsigned long long)cxt->start_sect, cxt->size, cxt->size / SECTOR_SIZE);
	mutex_init(&cxt->lock);

	/* Close file - we'll use MMC layer directly */
	fput(file);

	/* Check minimum size requirement */
	if (cxt->size < conf.kmsg_size * 2) {
		dev_err(&card->dev, "Device %s too small for pstore (%llu < %lu)\n",
			conf.device, cxt->size, conf.kmsg_size * 2);
		goto err_free;
	}

	/* Setup pstore device info */
	cxt->dev.flags = PSTORE_FLAGS_DMESG | PSTORE_FLAGS_PMSG | PSTORE_FLAGS_CONSOLE;
	cxt->dev.zone.total_size = cxt->size;
	cxt->dev.zone.kmsg_size = conf.kmsg_size;
	cxt->dev.zone.max_reason = conf.max_reason;
	cxt->dev.zone.pmsg_size = conf.pmsg_size;
	cxt->dev.zone.console_size = conf.console_size;
	cxt->dev.zone.ftrace_size = conf.ftrace_size;
	
	pr_info("pstore zone config: total=%lu, kmsg=%lu, pmsg=%lu, console=%lu\n",
		cxt->dev.zone.total_size, cxt->dev.zone.kmsg_size,
		cxt->dev.zone.pmsg_size, cxt->dev.zone.console_size);
	cxt->dev.zone.read = mmcpstore_read;
	cxt->dev.zone.write = mmcpstore_write;
	cxt->dev.zone.erase = mmcpstore_erase;
	cxt->dev.zone.panic_write = mmcpstore_panic_write;

	/* Register with pstore */
	ret = register_pstore_device(&cxt->dev);
	if (ret) {
		dev_err(&card->dev, "Failed to register pstore device: %d\n", ret);
		goto err_free;
	}

	mmcpstore_ctx = cxt;

	dev_info(&card->dev, "Registered %s as pstore backend (size: %llu bytes)\n",
		 conf.device, cxt->size);
	return;

err_free:
	kfree(cxt);
}

/**
 * mmcpstore_unregister - Unregister MMC pstore backend
 */
void mmcpstore_unregister(void)
{
	struct mmcpstore_context *cxt = mmcpstore_ctx;

	if (!cxt)
		return;

	unregister_pstore_device(&cxt->dev);
	kfree(cxt);
	mmcpstore_ctx = NULL;
}
