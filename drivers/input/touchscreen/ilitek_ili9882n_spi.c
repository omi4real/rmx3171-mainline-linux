// SPDX-License-Identifier: GPL-2.0-only
/*
 * Ilitek ILI9882N SPI TDDI touchscreen driver
 *
 * Host-download Intel HEX IRAM firmware loader and SPI touch protocol v5.6
 * driver for Ilitek ILI9882N TDDI panels wired over SPI (e.g. Realme Narzo 30A).
 * Uses TP-only reset GPIO cleanly without toggling the shared display LCM reset.
 */

#include <linux/atomic.h>
#include <linux/delay.h>
#include <linux/firmware.h>
#include <linux/gpio/consumer.h>
#include <linux/hex.h>
#include <linux/input.h>
#include <linux/input/mt.h>
#include <linux/input/touchscreen.h>
#include <linux/interrupt.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/property.h>
#include <linux/slab.h>
#include <linux/spi/spi.h>
#include <linux/string.h>
#include <linux/vmalloc.h>
#include <linux/wait.h>
#include <linux/workqueue.h>

#include <drm/drm_panel.h>

#define ILI_SPI_WRITE			0x82
#define ILI_SPI_READ			0x83
#define ILI_SPI_ACK			0xA3

#define ILI_SPI_BUF_SIZE		4096
#define ILI_IRAM_SPLIT_LEN		2048
#define ILI_MAX_HEX_SIZE		(256 * 1024)
#define ILI_MAX_TOUCHES			10
#define ILI_TP_COORD_MAX		2048

#define ILI_ICE_ENTER_CMD		0x25
#define ILI_ICE_ENTER_MCU_ON_CMD	0x1F
#define ILI_ICE_EXIT_CMD		0x1B

#define ILI_PID_ADDR			0x4009C
#define ILI_CODE_RESET_ADDR		0x40040
#define ILI_CODE_RESET_KEY		0xAE

#define ILI_BLOCK_TAG_AF		0xAF
#define ILI_BLOCK_TAG_B0		0xB0
#define ILI_FW_BLOCK_NUM		17
#define ILI_INFO_HEX_ST_OFF		0x4F
#define ILI_INFO_MP_HEX_OFF		0x1F
#define ILI_DLM_START_ADDR		0x20610

#define ILI_CMD_READ_DATA_CTRL		0xF6
#define ILI_CMD_GET_TP_INFO		0x20
#define ILI_CMD_GET_FW_VER		0x21
#define ILI_CMD_GET_PROTO_VER		0x22
#define ILI_CMD_GET_CORE_VER		0x23
#define ILI_CMD_GET_CORE_VER_NEW	0x24
#define ILI_CMD_GET_PANEL_INFO		0x29
#define ILI_CMD_GET_REPORT_FORMAT	0x37

#define ILI_PKT_DEMO_ID			0x5A
#define ILI_PKT_DEMO_LEN		43
#define ILI_PKT_DEMO_HIGH_RES_LEN	72
#define ILI_PKT_LOW_RES_CUST_LEN	(62 + 50)
#define ILI_PKT_HIGH_RES_CUST_LEN	(72 + 50)
#define ILI_PKT_INFO_HDR_LEN		3

#define ILI_POS_LOW_RES			0x00
#define ILI_POS_HIGH_RES		0x01
#define ILI_CUST_TYPE_OFF		0x1F

#define ILI_DEFAULT_WIDTH		720
#define ILI_DEFAULT_HEIGHT		1600
#define ILI_DEFAULT_FW			"tp/206AC/txd_ili9882n.bin"

static bool query_live_info;
module_param(query_live_info, bool, 0444);
MODULE_PARM_DESC(query_live_info,
		 "Query live SPI info commands during probe instead of HEX fw_info");

enum ili_fw_block {
	ILI_BLK_AP = 1,
	ILI_BLK_DATA = 2,
	ILI_BLK_TUNING = 3,
	ILI_BLK_MP = 5,
};

struct ili_fw_block_info {
	const char *name;
	u32 start;
	u32 end;
	u32 len;
	u32 fix_mem_start;
	u32 mem_start;
};

struct ili9882n_ts {
	struct spi_device *spi;
	struct device *dev;
	struct input_dev *input;
	struct touchscreen_properties prop;
	struct gpio_desc *reset_gpio;
	struct mutex lock;
	wait_queue_head_t inq;

	atomic_t ice_mode;
	atomic_t cmd_int_wait;
	bool report_enabled;
	bool irq_enabled;
	bool fw_loaded;

	u8 *spi_tx;
	u8 *spi_rx;
	u8 *iram_buf;
	u8 *fw_buf;
	const char *fw_name;

	struct drm_panel_follower panel_follower;
	struct work_struct resume_work;

	u32 chip_pid;
	u32 core_ver;
	u32 fw_ver;
	u32 proto_ver;
	u16 panel_w;
	u16 panel_h;
	u16 max_x;
	u16 max_y;
	u8 xch;
	u8 ych;
	bool trans_xy;
	u8 res_mode;
	u8 cust_type;
	u16 demo_pkt_len;

	u8 fw_info[80];
	struct ili_fw_block_info blocks[ILI_FW_BLOCK_NUM];
};

static u32 ili_calc_crc32(const u8 *buf, u32 start, u32 len)
{
	u32 crc = 0xFFFFFFFF;
	u32 i, j;

	for (i = start; i < start + len; i++) {
		crc ^= (u32)buf[i] << 24;
		for (j = 0; j < 8; j++) {
			if (crc & BIT(31))
				crc = (crc << 1) ^ 0x04C11DB7;
			else
				crc <<= 1;
		}
	}
	return crc;
}

static u8 ili_calc_pkt_checksum(const u8 *pkt, size_t len)
{
	u32 sum = 0;
	size_t i;

	for (i = 0; i < len; i++)
		sum += pkt[i];

	return (u8)((-(s32)sum) & 0xFF);
}

static int ili_spi_xfer_raw(struct ili9882n_ts *ts, const u8 *txbuf, unsigned int n_tx,
			    u8 *rxbuf, unsigned int n_rx)
{
	struct spi_transfer xfer = { };
	struct spi_message msg;
	unsigned int offset, duplex_len;
	bool ice = atomic_read(&ts->ice_mode);
	int ret;

	if (n_rx > ILI_SPI_BUF_SIZE)
		return -ENOMEM;

	spi_message_init(&msg);

	if (n_tx > 0 && n_rx > 0) {
		offset = ice ? 0 : 2;
		duplex_len = n_tx + n_rx + offset;
		if (duplex_len > ILI_SPI_BUF_SIZE)
			return -ENOMEM;

		memset(ts->spi_tx, 0, ILI_SPI_BUF_SIZE);
		memset(ts->spi_rx, 0, ILI_SPI_BUF_SIZE);
		memcpy(ts->spi_tx, txbuf, n_tx);

		xfer.tx_buf = ts->spi_tx;
		xfer.rx_buf = ts->spi_rx;
		xfer.len = duplex_len;
		spi_message_add_tail(&xfer, &msg);

		ret = spi_sync(ts->spi, &msg);
		if (ret)
			return ret;

		if (!ice && ts->spi_rx[1] != ILI_SPI_ACK) {
			dev_info_ratelimited(ts->dev, "SPI ACK mismatch (len=%u): rx=%*ph\n",
					     duplex_len, (int)min_t(unsigned int, duplex_len, 16),
					     ts->spi_rx);
			return -EAGAIN;
		}

		memcpy(rxbuf, ts->spi_rx + offset + 1, n_rx);
		return 0;
	}

	if (n_tx > ILI_SPI_BUF_SIZE) {
		xfer.tx_buf = txbuf;
		xfer.len = n_tx;
	} else {
		memcpy(ts->spi_tx, txbuf, n_tx);
		xfer.tx_buf = ts->spi_tx;
		xfer.len = n_tx;
	}
	spi_message_add_tail(&xfer, &msg);
	return spi_sync(ts->spi, &msg);
}

static int ili_spi_wrapper(struct ili9882n_ts *ts, const u8 *txbuf, u32 wlen,
			   u8 *rxbuf, u32 rlen, bool wait_irq)
{
	u8 wdata[128] = { };
	u8 rcmd = ILI_SPI_READ;
	bool ice = atomic_read(&ts->ice_mode);
	u32 hdr_len;
	int ret;

	if (wait_irq)
		atomic_set(&ts->cmd_int_wait, 1);

	if (wlen > 0) {
		if (wlen > sizeof(wdata) - 3) {
			ret = -EINVAL;
			goto err_clear_wait;
		}

		wdata[0] = ILI_SPI_WRITE;
		if (ice) {
			hdr_len = 1;
		} else {
			wdata[1] = (wlen >> 8) & 0xFF;
			wdata[2] = wlen & 0xFF;
			hdr_len = 3;
			mdelay(1);
		}
		memcpy(&wdata[hdr_len], txbuf, wlen);

		ret = ili_spi_xfer_raw(ts, wdata, wlen + hdr_len, NULL, 0);
		if (ret)
			goto err_clear_wait;

		if (!rlen)
			goto out_clear_wait;
	}

	if (rlen > 0) {
		if (!ice && wait_irq) {
			if (!wait_event_interruptible_timeout(
					ts->inq,
					!atomic_read(&ts->cmd_int_wait),
					msecs_to_jiffies(300))) {
				atomic_set(&ts->cmd_int_wait, 0);
				dev_dbg(ts->dev, "INT wait timed out, attempting SPI read anyway\n");
			}
		}

		ret = ili_spi_xfer_raw(ts, &rcmd, 1, rxbuf, rlen);
		if (ret)
			goto err_clear_wait;
	}

out_clear_wait:
	atomic_set(&ts->cmd_int_wait, 0);
	return 0;

err_clear_wait:
	atomic_set(&ts->cmd_int_wait, 0);
	return ret;
}

static int ili_ice_mode_ctrl(struct ili9882n_ts *ts, bool enable, bool mcu_on)
{
	u8 cmd[4] = { enable ? (mcu_on ? ILI_ICE_ENTER_MCU_ON_CMD : ILI_ICE_ENTER_CMD) : ILI_ICE_EXIT_CMD,
		      0x62, 0x10, 0x18 };
	int ret;

	if (enable) {
		if (atomic_read(&ts->ice_mode))
			return 0;
		atomic_set(&ts->ice_mode, 1);
		ret = ili_spi_wrapper(ts, cmd, sizeof(cmd), NULL, 0, false);
		if (ret)
			atomic_set(&ts->ice_mode, 0);
		return ret;
	}

	if (!atomic_read(&ts->ice_mode))
		return 0;
	ret = ili_spi_wrapper(ts, cmd, sizeof(cmd), NULL, 0, false);
	if (!ret)
		atomic_set(&ts->ice_mode, 0);
	return ret;
}

static int ili_ice_write(struct ili9882n_ts *ts, u32 addr, u32 data, int len)
{
	u8 txbuf[8] = {
		ILI_ICE_ENTER_CMD,
		addr & 0xFF,
		(addr >> 8) & 0xFF,
		(addr >> 16) & 0xFF,
	};
	int i;

	if (len <= 0 || len > 4)
		return -EINVAL;
	for (i = 0; i < len; i++)
		txbuf[4 + i] = (data >> (8 * i)) & 0xFF;

	return ili_spi_wrapper(ts, txbuf, 4 + len, NULL, 0, false);
}

static int ili_ice_read(struct ili9882n_ts *ts, u32 addr, u32 *data, int len)
{
	u8 txbuf[4] = {
		ILI_ICE_ENTER_CMD,
		addr & 0xFF,
		(addr >> 8) & 0xFF,
		(addr >> 16) & 0xFF,
	};
	u8 rxbuf[4] = { };
	int i, ret;

	if (len <= 0 || len > 4)
		return -EINVAL;

	ret = ili_spi_wrapper(ts, txbuf, sizeof(txbuf), NULL, 0, false);
	if (ret)
		return ret;

	ret = ili_spi_wrapper(ts, NULL, 0, rxbuf, len, false);
	if (ret)
		return ret;

	*data = 0;
	for (i = 0; i < len; i++)
		*data |= (u32)rxbuf[i] << (8 * i);

	return 0;
}

static void ili_tp_hw_reset(struct ili9882n_ts *ts)
{
	/* Only pulse TP-specific GPIO23; never touch shared LCM GPIO45. */
	gpiod_set_value_cansleep(ts->reset_gpio, 0);
	mdelay(1);
	gpiod_set_value_cansleep(ts->reset_gpio, 1);
	mdelay(5);
	gpiod_set_value_cansleep(ts->reset_gpio, 0);
	mdelay(10);
}

static int ili_hex_byte(const char *p)
{
	int hi = hex_to_bin(p[0]);
	int lo = hex_to_bin(p[1]);

	if (hi < 0 || lo < 0)
		return -EINVAL;
	return (hi << 4) | lo;
}

static int ili_hex_val(const char *p, int digits, u32 *out)
{
	u32 val = 0;
	int i, nibble;

	for (i = 0; i < digits; i++) {
		nibble = hex_to_bin(p[i]);
		if (nibble < 0)
			return -EINVAL;
		val = (val << 4) | nibble;
	}
	*out = val;
	return 0;
}

static int ili_parse_hex_fw(struct ili9882n_ts *ts, const struct firmware *fw, u8 *pfw)
{
	struct ili_fw_block_info *blk;
	u32 i = 0, ex_addr = 0, len, addr, rtype, num, start, end, fm;
	u32 k, info_addr;
	int val;
	bool saw_af = false;

	memset(pfw, 0xFF, ILI_MAX_HEX_SIZE);
	memset(ts->blocks, 0, sizeof(ts->blocks));
	for (k = 0; k < ILI_FW_BLOCK_NUM; k++)
		ts->blocks[k].fix_mem_start = U32_MAX;

	while (i < fw->size) {
		if (fw->data[i] != ':') {
			i++;
			continue;
		}
		if (i + 11 > fw->size)
			return -EINVAL;

		if (ili_hex_val((const char *)&fw->data[i + 1], 2, &len) ||
		    ili_hex_val((const char *)&fw->data[i + 3], 4, &addr) ||
		    ili_hex_val((const char *)&fw->data[i + 7], 2, &rtype))
			return -EINVAL;

		if (i + 9 + len * 2 + 2 > fw->size)
			return -EINVAL;

		if (rtype == 0x04 && len >= 2) {
			if (ili_hex_val((const char *)&fw->data[i + 9], 4, &ex_addr))
				return -EINVAL;
		} else if (rtype == 0x02 && len >= 2) {
			u32 seg;

			if (ili_hex_val((const char *)&fw->data[i + 9], 4, &seg))
				return -EINVAL;
			ex_addr = seg >> 12;
		} else if (rtype == ILI_BLOCK_TAG_AF && len >= 7) {
			if (ili_hex_val((const char *)&fw->data[i + 9], 6, &start) ||
			    ili_hex_val((const char *)&fw->data[i + 15], 6, &end) ||
			    ili_hex_val((const char *)&fw->data[i + 21], 2, &num))
				return -EINVAL;
			if (num >= ILI_FW_BLOCK_NUM || end < start)
				return -EINVAL;
			blk = &ts->blocks[num];
			blk->start = start;
			blk->end = end;
			blk->len = end - start + 1;
			saw_af = true;
		} else if (rtype == ILI_BLOCK_TAG_B0 && saw_af && len >= 4) {
			if (ili_hex_val((const char *)&fw->data[i + 9], 6, &fm) ||
			    ili_hex_val((const char *)&fw->data[i + 15], 2, &num))
				return -EINVAL;
			if (num >= ILI_FW_BLOCK_NUM)
				return -EINVAL;
			ts->blocks[num].fix_mem_start = fm;
		} else if (rtype == 0x00) {
			u32 full_addr = (ex_addr << 16) + addr;

			if (full_addr + len > ILI_MAX_HEX_SIZE)
				return -EINVAL;
			for (k = 0; k < len; k++) {
				val = ili_hex_byte((const char *)&fw->data[i + 9 + k * 2]);
				if (val < 0)
					return val;
				pfw[full_addr + k] = (u8)val;
			}
		}

		i += 11 + len * 2;
	}

	if (!saw_af || !ts->blocks[ILI_BLK_AP].len)
		return -EINVAL;

	ts->blocks[ILI_BLK_AP].name = "AP";
	ts->blocks[ILI_BLK_DATA].name = "DATA";
	ts->blocks[ILI_BLK_TUNING].name = "TUNING";

	ts->blocks[ILI_BLK_AP].mem_start =
		(ts->blocks[ILI_BLK_AP].fix_mem_start != U32_MAX) ?
		ts->blocks[ILI_BLK_AP].fix_mem_start : 0;
	ts->blocks[ILI_BLK_DATA].mem_start =
		(ts->blocks[ILI_BLK_DATA].fix_mem_start != U32_MAX) ?
		ts->blocks[ILI_BLK_DATA].fix_mem_start : ILI_DLM_START_ADDR;
	ts->blocks[ILI_BLK_TUNING].mem_start =
		(ts->blocks[ILI_BLK_TUNING].fix_mem_start != U32_MAX) ?
		ts->blocks[ILI_BLK_TUNING].fix_mem_start :
		ts->blocks[ILI_BLK_DATA].mem_start + ts->blocks[ILI_BLK_DATA].len;

	for (k = 0; k < ILI_FW_BLOCK_NUM; k++) {
		blk = &ts->blocks[k];
		if (!blk->len)
			continue;
		if (blk->end + 1 > ILI_MAX_HEX_SIZE || blk->len < 4)
			return -EINVAL;
		{
			u32 calc = ili_calc_crc32(pfw, blk->start, blk->len - 4);
			u32 file_crc = ((u32)pfw[blk->end - 3] << 24) |
				       ((u32)pfw[blk->end - 2] << 16) |
				       ((u32)pfw[blk->end - 1] << 8) |
				       (u32)pfw[blk->end];
			if (calc != file_crc) {
				dev_err(ts->dev, "block %u CRC mismatch (calc=%#010x file=%#010x)\n",
					k, calc, file_crc);
				return -EINVAL;
			}
		}
	}

	info_addr = ts->blocks[ILI_BLK_AP].end - ILI_INFO_HEX_ST_OFF;
	if (info_addr + sizeof(ts->fw_info) <= ILI_MAX_HEX_SIZE)
		memcpy(ts->fw_info, &pfw[info_addr], sizeof(ts->fw_info));

	return 0;
}

static int ili_calc_hw_dma_crc(struct ili9882n_ts *ts, u32 start_addr, u32 block_size, u32 *crc_out)
{
	u32 busy = 0;
	int count = 80;
	int ret;

	/* Follow RMX3171 / ILI9882N DMA CRC register sequence in ICE mode. */
	ret = ili_ice_write(ts, 0x072104, start_addr, 4);
	ret |= ili_ice_write(ts, 0x072108, 0x80000001, 4);
	ret |= ili_ice_write(ts, 0x072114, 0x0002725C, 4);
	ret |= ili_ice_write(ts, 0x072118, 0x80000000, 4);
	ret |= ili_ice_write(ts, 0x07211C, block_size, 4);
	ret |= ili_ice_write(ts, 0x041016, 0x00, 1);
	ret |= ili_ice_write(ts, 0x041017, 0x03, 1);
	ret |= ili_ice_write(ts, 0x041016, 0x01, 1);
	ret |= ili_ice_write(ts, 0x072100, 0x02000000, 4);
	ret |= ili_ice_write(ts, 0x048006, 0x02, 1);
	ret |= ili_ice_write(ts, 0x072100, 0x01000000, 4);
	if (ret)
		return -EIO;

	while (count-- > 0) {
		mdelay(1);
		if (ili_ice_read(ts, 0x048006, &busy, sizeof(u8)) == 0 && (busy & 0x02))
			break;
	}
	if (count < 0) {
		dev_err(ts->dev, "HW DMA CRC busy timeout (status=%#x)\n", busy);
		return -ETIMEDOUT;
	}

	return ili_ice_read(ts, 0x04101C, crc_out, sizeof(u32));
}

static int ili_iram_program_block(struct ili9882n_ts *ts, u32 start, const u8 *wbuf, u32 wlen)
{
	u32 addr, off, end = start + wlen;

	for (addr = start, off = 0; addr < end; addr += ILI_IRAM_SPLIT_LEN, off += ILI_IRAM_SPLIT_LEN) {
		u32 chunk = min_t(u32, ILI_IRAM_SPLIT_LEN, end - addr);
		u32 pad_chunk = ALIGN(chunk, 4);
		int ret;

		ts->iram_buf[0] = ILI_SPI_WRITE;
		ts->iram_buf[1] = ILI_ICE_ENTER_CMD;
		ts->iram_buf[2] = addr & 0xFF;
		ts->iram_buf[3] = (addr >> 8) & 0xFF;
		ts->iram_buf[4] = (addr >> 16) & 0xFF;

		memcpy(&ts->iram_buf[5], &wbuf[off], chunk);
		if (pad_chunk > chunk)
			memset(&ts->iram_buf[5 + chunk], 0xFF, pad_chunk - chunk);

		ret = ili_spi_xfer_raw(ts, ts->iram_buf, pad_chunk + 5, NULL, 0);
		if (ret)
			return ret;
	}

	return 0;
}

static int ili_iram_read_tail_crc(struct ili9882n_ts *ts, u32 crc_addr, u32 *crc_out)
{
	u8 cmd[4] = {
		ILI_ICE_ENTER_CMD,
		crc_addr & 0xFF,
		(crc_addr >> 8) & 0xFF,
		(crc_addr >> 16) & 0xFF,
	};
	u8 buf[4] = { };
	int ret;

	ret = ili_spi_wrapper(ts, cmd, sizeof(cmd), NULL, 0, false);
	if (ret)
		return ret;
	ret = ili_spi_wrapper(ts, NULL, 0, buf, sizeof(buf), false);
	if (ret)
		return ret;

	*crc_out = ((u32)buf[0] << 24) | ((u32)buf[1] << 16) | ((u32)buf[2] << 8) | buf[3];
	return 0;
}

static void ili_free_fw_buf(void *data)
{
	struct ili9882n_ts *ts = data;

	vfree(ts->fw_buf);
	ts->fw_buf = NULL;
	ts->fw_loaded = false;
}

static int ili_load_firmware_image(struct ili9882n_ts *ts)
{
	const struct firmware *fw;
	u8 *pfw;
	int ret;

	if (ts->fw_loaded)
		return 0;

	pfw = vmalloc(ILI_MAX_HEX_SIZE);
	if (!pfw)
		return -ENOMEM;

	ret = request_firmware(&fw, ts->fw_name, ts->dev);
	if (ret) {
		dev_err(ts->dev, "failed to request touch firmware %s: %d\n", ts->fw_name, ret);
		vfree(pfw);
		return ret;
	}

	ret = ili_parse_hex_fw(ts, fw, pfw);
	release_firmware(fw);
	if (ret) {
		dev_err(ts->dev, "failed to parse Ilitek HEX firmware %s: %d\n", ts->fw_name, ret);
		vfree(pfw);
		return ret;
	}

	ts->fw_buf = pfw;
	ts->fw_loaded = true;
	return 0;
}

static int ili_program_iram(struct ili9882n_ts *ts)
{
	static const enum ili_fw_block ap_blocks[] = {
		ILI_BLK_AP, ILI_BLK_DATA, ILI_BLK_TUNING,
	};
	const u8 *pfw;
	int i, ret;

	ret = ili_load_firmware_image(ts);
	if (ret)
		return ret;

	pfw = ts->fw_buf;
	ili_tp_hw_reset(ts);

	ret = ili_ice_mode_ctrl(ts, true, false);
	if (ret)
		return ret;

	ret = ili_ice_read(ts, ILI_PID_ADDR, &ts->chip_pid, sizeof(u32));
	if (ret) {
		dev_err(ts->dev, "failed to read chip PID: %d\n", ret);
		goto out_exit_ice;
	}

	{
		u16 chip_id = ts->chip_pid >> 16;

		dev_info(ts->dev, "ILI chip PID raw=0x%08x (ID=0x%04x)\n", ts->chip_pid, chip_id);
		if (chip_id != 0x9881 && chip_id != 0x9882) {
			dev_err(ts->dev, "unexpected chip ID 0x%04x (expected 0x9881/0x9882)\n",
				chip_id);
			ret = -ENODEV;
			goto out_exit_ice;
		}
	}

	for (i = 0; i < ARRAY_SIZE(ap_blocks); i++) {
		const struct ili_fw_block_info *blk = &ts->blocks[ap_blocks[i]];
		u32 sw_crc, dma_crc = 0, iram_crc = 0;

		if (!blk->len)
			continue;

		ret = ili_iram_program_block(ts, blk->mem_start, pfw + blk->start, blk->len);
		if (ret) {
			dev_err(ts->dev, "%s IRAM program failed: %d\n", blk->name, ret);
			goto out_exit_ice;
		}

		sw_crc = ili_calc_crc32(pfw, blk->start, blk->len - 4);
		ret = ili_calc_hw_dma_crc(ts, blk->mem_start, blk->len - 4, &dma_crc);
		if (ret)
			goto out_exit_ice;

		ret = ili_iram_read_tail_crc(ts, blk->mem_start + blk->len - 4, &iram_crc);
		if (ret)
			goto out_exit_ice;

		dev_info(ts->dev, "%s CRC: hex=0x%08x dma=0x%08x iram=0x%08x len=0x%x\n",
			 blk->name, sw_crc, dma_crc, iram_crc, blk->len - 4);

		if (sw_crc != dma_crc || iram_crc != dma_crc) {
			dev_err(ts->dev, "%s IRAM CRC mismatch!\n", blk->name);
			ret = -EIO;
			goto out_exit_ice;
		}
	}

	ret = ili_ice_write(ts, ILI_CODE_RESET_ADDR, ILI_CODE_RESET_KEY, 1);
	if (ret) {
		dev_err(ts->dev, "TP IC code reset failed: %d\n", ret);
		goto out_exit_ice;
	}

	ret = ili_ice_mode_ctrl(ts, false, false);
	msleep(60);
	return ret;

out_exit_ice:
	ili_ice_mode_ctrl(ts, false, false);
	return ret;
}

static int ili_send_pre_and_read(struct ili9882n_ts *ts, u8 cmd_byte, u8 *rxbuf, u32 rlen, bool send_pre)
{
	u8 pre[2] = { ILI_CMD_READ_DATA_CTRL, cmd_byte };
	int attempt, ret;

	for (attempt = 0; attempt < 5; attempt++) {
		memset(rxbuf, 0, rlen);
		if (send_pre) {
			ret = ili_spi_wrapper(ts, pre, sizeof(pre), NULL, 0, false);
			if (ret) {
				msleep(10);
				continue;
			}
		}

		ret = ili_spi_wrapper(ts, &cmd_byte, 1, rxbuf, rlen, true);
		if (ret == 0 && rxbuf[0] == cmd_byte)
			return 0;

		msleep(15);
	}

	return -EIO;
}

static int ili_check_spi_ack(struct ili9882n_ts *ts)
{
	u8 tx = ILI_SPI_WRITE;
	u8 rx = 0;
	int attempt, ret = -EIO;

	for (attempt = 0; attempt < 5; attempt++) {
		ret = ili_spi_xfer_raw(ts, &tx, 1, &rx, 1);
		if (ret == 0) {
			dev_info(ts->dev, "Normal-mode SPI ACK OK (0x%02x)\n", ts->spi_rx[1]);
			return 0;
		}
		msleep(10);
	}

	dev_warn(ts->dev, "Normal-mode SPI ACK failed after retries: %d\n", ret);
	return ret;
}

static void ili_query_live_info(struct ili9882n_ts *ts)
{
	u8 buf[16] = { };
	int ret;

	/* Defaults derived from parsed HEX fw_info in case a query retries out */
	ts->panel_w = ILI_DEFAULT_WIDTH;
	ts->panel_h = ILI_DEFAULT_HEIGHT;
	ts->max_x = ILI_TP_COORD_MAX - 1;
	ts->max_y = ILI_TP_COORD_MAX - 1;
	ts->res_mode = ILI_POS_LOW_RES;
	ts->cust_type = ILI_CUST_TYPE_OFF;

	if (!query_live_info) {
		ts->core_ver = (ts->fw_info[68] << 24) | (ts->fw_info[69] << 16) |
			       (ts->fw_info[70] << 8) | ts->fw_info[71];
		ts->proto_ver = (ts->fw_info[72] << 16) | (ts->fw_info[73] << 8) | ts->fw_info[74];
		ts->fw_ver = (ts->fw_info[48] << 24) | (ts->fw_info[49] << 16) |
			     (ts->fw_info[50] << 8) | ts->fw_info[51];
		ts->max_x = (ts->fw_info[9] << 8) | ts->fw_info[8];
		ts->max_y = (ts->fw_info[11] << 8) | ts->fw_info[10];
		ts->xch = ts->fw_info[12];
		ts->ych = ts->fw_info[14];
		ts->trans_xy = false;
		ts->demo_pkt_len = ILI_PKT_DEMO_LEN;
		dev_info(ts->dev,
			 "HEX info: core=%u.%u.%u.%u proto=%u.%u.%u fw=%u.%u.%u.%u tp=%ux%u ch=%ux%u panel=%ux%u pkt_len=%u\n",
			 ts->fw_info[68], ts->fw_info[69], ts->fw_info[70], ts->fw_info[71],
			 ts->fw_info[72], ts->fw_info[73], ts->fw_info[74],
			 ts->fw_info[48], ts->fw_info[49], ts->fw_info[50], ts->fw_info[51],
			 ts->max_x, ts->max_y, ts->xch, ts->ych,
			 ts->panel_w, ts->panel_h, ts->demo_pkt_len);
		return;
	}

	if (!ili_send_pre_and_read(ts, ILI_CMD_GET_CORE_VER_NEW, buf, 6, true)) {
		ts->core_ver = (buf[1] << 24) | (buf[2] << 16) | (buf[3] << 8) | buf[4];
		dev_info(ts->dev, "Core version = %u.%u.%u.%u\n",
			 buf[1], buf[2], buf[3], buf[4]);
	} else {
		ts->core_ver = (ts->fw_info[68] << 24) | (ts->fw_info[69] << 16) |
			       (ts->fw_info[70] << 8) | ts->fw_info[71];
		dev_warn(ts->dev, "Core version query failed, using HEX %u.%u.%u.%u\n",
			 ts->fw_info[68], ts->fw_info[69], ts->fw_info[70], ts->fw_info[71]);
	}

	if (!ili_send_pre_and_read(ts, ILI_CMD_GET_PROTO_VER, buf, 4, true)) {
		ts->proto_ver = (buf[1] << 16) | (buf[2] << 8) | buf[3];
		dev_info(ts->dev, "Protocol version = %u.%u.%u\n", buf[1], buf[2], buf[3]);
	} else {
		ts->proto_ver = (ts->fw_info[72] << 16) | (ts->fw_info[73] << 8) | ts->fw_info[74];
		dev_info(ts->dev, "Protocol version (HEX) = %u.%u.%u\n",
			 ts->fw_info[72], ts->fw_info[73], ts->fw_info[74]);
	}

	if (!ili_send_pre_and_read(ts, ILI_CMD_GET_FW_VER, buf, 9, true)) {
		ts->fw_ver = (buf[1] << 24) | (buf[2] << 16) | (buf[3] << 8) | buf[4];
		dev_info(ts->dev, "Firmware version = %u.%u.%u.%u (MP %u.%u.%u.%u)\n",
			 buf[1], buf[2], buf[3], buf[4], buf[5], buf[6], buf[7], buf[8]);
	} else {
		ts->fw_ver = (ts->fw_info[48] << 24) | (ts->fw_info[49] << 16) |
			     (ts->fw_info[50] << 8) | ts->fw_info[51];
		dev_info(ts->dev, "Firmware version (HEX) = %u.%u.%u.%u\n",
			 ts->fw_info[48], ts->fw_info[49], ts->fw_info[50], ts->fw_info[51]);
	}

	if (!ili_send_pre_and_read(ts, ILI_CMD_GET_TP_INFO, buf, 14, true)) {
		ts->max_x = (buf[4] << 8) | buf[3];
		ts->max_y = (buf[6] << 8) | buf[5];
		ts->xch = buf[7];
		ts->ych = buf[8];
		dev_info(ts->dev, "TP info: max_x=%u max_y=%u xch=%u ych=%u\n",
			 ts->max_x, ts->max_y, ts->xch, ts->ych);
	} else {
		ts->max_x = (ts->fw_info[9] << 8) | ts->fw_info[8];
		ts->max_y = (ts->fw_info[11] << 8) | ts->fw_info[10];
		ts->xch = ts->fw_info[12];
		ts->ych = ts->fw_info[14];
		dev_info(ts->dev, "TP info (HEX): max_x=%u max_y=%u xch=%u ych=%u\n",
			 ts->max_x, ts->max_y, ts->xch, ts->ych);
	}

	ret = ili_send_pre_and_read(ts, ILI_CMD_GET_PANEL_INFO, buf, 6, false);
	if (!ret && ((buf[1] << 8) | buf[2]) > 0 && ((buf[3] << 8) | buf[4]) > 0) {
		ts->panel_w = (buf[1] << 8) | buf[2];
		ts->panel_h = (buf[3] << 8) | buf[4];
		ts->trans_xy = buf[5] != 0;
	}
	dev_info(ts->dev, "Panel info: %ux%u trans_xy=%u\n",
		 ts->panel_w, ts->panel_h, ts->trans_xy);

	if (!ili_send_pre_and_read(ts, ILI_CMD_GET_REPORT_FORMAT, buf, 2, false)) {
		ts->res_mode = buf[1] & 0x07;
		ts->cust_type = buf[1] >> 3;
	}

	if (ts->cust_type == ILI_CUST_TYPE_OFF && ts->res_mode == ILI_POS_LOW_RES)
		ts->demo_pkt_len = ILI_PKT_DEMO_LEN;
	else if (ts->cust_type != ILI_CUST_TYPE_OFF && ts->res_mode == ILI_POS_LOW_RES)
		ts->demo_pkt_len = ILI_PKT_LOW_RES_CUST_LEN;
	else if (ts->cust_type == ILI_CUST_TYPE_OFF && ts->res_mode == ILI_POS_HIGH_RES)
		ts->demo_pkt_len = ILI_PKT_DEMO_HIGH_RES_LEN;
	else
		ts->demo_pkt_len = ILI_PKT_HIGH_RES_CUST_LEN;

	dev_info(ts->dev, "Report format: res_mode=%u cust_type=%u pkt_len=%u\n",
		 ts->res_mode, ts->cust_type, ts->demo_pkt_len);
}

static void ili_report_demo_packet(struct ili9882n_ts *ts, const u8 *pkt)
{
	const int base = (ts->cust_type != ILI_CUST_TYPE_OFF) ? ILI_PKT_INFO_HDR_LEN : 0;
	int i;

	for (i = 0; i < ILI_MAX_TOUCHES; i++) {
		u32 raw_x, raw_y, x, y;
		const u8 *slot;
		bool down = false;

		if (ts->res_mode == ILI_POS_HIGH_RES) {
			slot = &pkt[5 * i + 1 + ILI_PKT_INFO_HDR_LEN];
			if (slot[0] != 0xFF || slot[1] != 0xFF || slot[2] != 0xFF || slot[3] != 0xFF) {
				raw_x = (slot[0] << 8) | slot[1];
				raw_y = (slot[2] << 8) | slot[3];
				down = true;
			}
		} else {
			slot = &pkt[4 * i + 1 + base];
			if (slot[0] != 0xFF || slot[1] != 0xFF || slot[2] != 0xFF) {
				raw_x = ((slot[0] & 0xF0) << 4) | slot[1];
				raw_y = ((slot[0] & 0x0F) << 8) | slot[2];
				down = true;
			}
		}

		input_mt_slot(ts->input, i);
		input_mt_report_slot_state(ts->input, MT_TOOL_FINGER, down);
		if (!down)
			continue;

		if (ts->trans_xy) {
			x = raw_x;
			y = raw_y;
		} else if (ts->res_mode == ILI_POS_HIGH_RES) {
			x = raw_x * ts->panel_w / 16384;
			y = raw_y * ts->panel_h / 16384;
		} else {
			x = raw_x * ts->panel_w / ILI_TP_COORD_MAX;
			y = raw_y * ts->panel_h / ILI_TP_COORD_MAX;
		}

		x = clamp_t(u32, x, 0, ts->panel_w - 1);
		y = clamp_t(u32, y, 0, ts->panel_h - 1);
		touchscreen_report_pos(ts->input, &ts->prop, x, y, true);
	}

	input_mt_sync_frame(ts->input);
	input_sync(ts->input);
}

static irqreturn_t ili9882n_irq_handler(int irq, void *dev_id)
{
	struct ili9882n_ts *ts = dev_id;
	u8 pkt[128] = { };
	u8 expected_csum;
	u32 rlen;
	int ret;

	if (atomic_read(&ts->cmd_int_wait)) {
		atomic_set(&ts->cmd_int_wait, 0);
		wake_up_interruptible(&ts->inq);
		return IRQ_HANDLED;
	}

	if (!ts->report_enabled)
		return IRQ_HANDLED;

	mutex_lock(&ts->lock);
	rlen = min_t(u32, ts->demo_pkt_len, sizeof(pkt));
	if (rlen > 0) {
		ret = ili_spi_wrapper(ts, NULL, 0, pkt, rlen, false);
		if (ret == 0 && pkt[0] == ILI_PKT_DEMO_ID) {
			expected_csum = ili_calc_pkt_checksum(pkt, rlen - 1);
			if (expected_csum == pkt[rlen - 1])
				ili_report_demo_packet(ts, pkt);
			else
				dev_info_ratelimited(ts->dev,
						     "packet checksum error calc=0x%02x pkt=0x%02x\n",
						     expected_csum, pkt[rlen - 1]);
		} else if (ret == 0) {
			dev_info_ratelimited(ts->dev, "unexpected touch pkt=%02x %02x %02x %02x\n",
					     pkt[0], pkt[1], pkt[2], pkt[3]);
		}
	}
	mutex_unlock(&ts->lock);

	return IRQ_HANDLED;
}

static void ili_release_all_touches(struct ili9882n_ts *ts)
{
	int i;

	if (!ts->input)
		return;

	for (i = 0; i < ILI_MAX_TOUCHES; i++) {
		input_mt_slot(ts->input, i);
		input_mt_report_slot_state(ts->input, MT_TOOL_FINGER, false);
	}
	input_mt_sync_frame(ts->input);
	input_sync(ts->input);
}

static void ili9882n_resume_work(struct work_struct *work)
{
	struct ili9882n_ts *ts = container_of(work, struct ili9882n_ts, resume_work);
	int attempt, ret = -EIO;

	mutex_lock(&ts->lock);
	for (attempt = 0; attempt < 2; attempt++) {
		ret = ili_program_iram(ts);
		if (!ret)
			break;
		msleep(20);
	}
	if (ret) {
		dev_err(ts->dev, "ILI9882N TDDI resume FW download failed: %d\n", ret);
		mutex_unlock(&ts->lock);
		return;
	}

	if (query_live_info) {
		ili_check_spi_ack(ts);
		ili_query_live_info(ts);
	}

	ts->report_enabled = true;
	if (!ts->irq_enabled) {
		irq_set_irqchip_state(ts->spi->irq, IRQCHIP_STATE_PENDING, false);
		enable_irq(ts->spi->irq);
		ts->irq_enabled = true;
	}
	mutex_unlock(&ts->lock);
}

static int ili9882n_panel_prepared(struct drm_panel_follower *follower)
{
	struct ili9882n_ts *ts = container_of(follower, struct ili9882n_ts, panel_follower);

	schedule_work(&ts->resume_work);
	return 0;
}

static int ili9882n_panel_unpreparing(struct drm_panel_follower *follower)
{
	struct ili9882n_ts *ts = container_of(follower, struct ili9882n_ts, panel_follower);

	cancel_work_sync(&ts->resume_work);

	/*
	 * Disable the IRQ before taking ts->lock because the threaded IRQ handler
	 * also acquires ts->lock; panel->follower_lock serializes prepare/unprepare.
	 */
	if (ts->irq_enabled) {
		disable_irq(ts->spi->irq);
		ts->irq_enabled = false;
	}

	mutex_lock(&ts->lock);
	ts->report_enabled = false;
	ili_release_all_touches(ts);
	mutex_unlock(&ts->lock);

	return 0;
}

static const struct drm_panel_follower_funcs ili9882n_panel_follower_funcs = {
	.panel_prepared = ili9882n_panel_prepared,
	.panel_unpreparing = ili9882n_panel_unpreparing,
};

static int ili9882n_spi_probe(struct spi_device *spi)
{
	struct ili9882n_ts *ts;
	struct input_dev *input;
	bool follower = drm_is_panel_follower(&spi->dev);
	unsigned long irq_flags = IRQF_ONESHOT;
	int ret;

	if (!spi->irq) {
		dev_err(&spi->dev, "missing SPI touchscreen IRQ\n");
		return -EINVAL;
	}

	ts = devm_kzalloc(&spi->dev, sizeof(*ts), GFP_KERNEL);
	if (!ts)
		return -ENOMEM;

	ts->spi = spi;
	ts->dev = &spi->dev;
	spi_set_drvdata(spi, ts);

	mutex_init(&ts->lock);
	init_waitqueue_head(&ts->inq);
	INIT_WORK(&ts->resume_work, ili9882n_resume_work);

	ts->spi_tx = devm_kmalloc(&spi->dev, ILI_SPI_BUF_SIZE, GFP_KERNEL);
	ts->spi_rx = devm_kmalloc(&spi->dev, ILI_SPI_BUF_SIZE, GFP_KERNEL);
	ts->iram_buf = devm_kmalloc(&spi->dev, ILI_IRAM_SPLIT_LEN + 8, GFP_KERNEL);
	if (!ts->spi_tx || !ts->spi_rx || !ts->iram_buf)
		return -ENOMEM;

	ts->reset_gpio = devm_gpiod_get(&spi->dev, "reset", GPIOD_OUT_LOW);
	if (IS_ERR(ts->reset_gpio))
		return dev_err_probe(&spi->dev, PTR_ERR(ts->reset_gpio),
				     "failed to get TP reset GPIO\n");

	if (device_property_read_string(&spi->dev, "firmware-name", &ts->fw_name))
		ts->fw_name = ILI_DEFAULT_FW;

	spi->mode = SPI_MODE_0;
	spi->bits_per_word = 8;
	spi->max_speed_hz = min_t(u32, spi->max_speed_hz ? spi->max_speed_hz : 4000000, 4000000);
	if (!spi->cs_setup.value) {
		spi->cs_setup.value = 300;
		spi->cs_setup.unit = SPI_DELAY_UNIT_NSECS;
	}
	if (!spi->cs_hold.value) {
		spi->cs_hold.value = 300;
		spi->cs_hold.unit = SPI_DELAY_UNIT_NSECS;
	}
	if (!spi->cs_inactive.value) {
		spi->cs_inactive.value = 300;
		spi->cs_inactive.unit = SPI_DELAY_UNIT_NSECS;
	}
	ret = spi_setup(spi);
	if (ret)
		return dev_err_probe(&spi->dev, ret, "spi_setup failed\n");

	ret = devm_add_action_or_reset(&spi->dev, ili_free_fw_buf, ts);
	if (ret)
		return ret;

	mutex_lock(&ts->lock);
	ret = ili_load_firmware_image(ts);
	if (!ret && !follower) {
		ret = ili_program_iram(ts);
		if (!ret && query_live_info)
			ili_check_spi_ack(ts);
	}
	mutex_unlock(&ts->lock);
	if (ret)
		return dev_err_probe(&spi->dev, ret, "ILI9882N firmware preparation failed\n");

	if (follower)
		irq_flags |= IRQF_NO_AUTOEN;

	ret = devm_request_threaded_irq(&spi->dev, spi->irq, NULL,
					ili9882n_irq_handler,
					irq_flags,
					dev_name(&spi->dev), ts);
	if (ret)
		return dev_err_probe(&spi->dev, ret, "failed to request IRQ %d\n", spi->irq);

	ts->irq_enabled = !follower;

	mutex_lock(&ts->lock);
	ili_query_live_info(ts);
	mutex_unlock(&ts->lock);

	input = devm_input_allocate_device(&spi->dev);
	if (!input)
		return -ENOMEM;

	ts->input = input;
	input->name = "Ilitek ILI9882N SPI Touchscreen";
	input->phys = "input/ts";
	input->id.bustype = BUS_SPI;
	input->id.vendor = 0x222a;
	input->id.product = 0x9882;

	input_set_abs_params(input, ABS_MT_POSITION_X, 0, ts->panel_w - 1, 0, 0);
	input_set_abs_params(input, ABS_MT_POSITION_Y, 0, ts->panel_h - 1, 0, 0);
	touchscreen_parse_properties(input, true, &ts->prop);

	ret = input_mt_init_slots(input, ILI_MAX_TOUCHES,
				  INPUT_MT_DIRECT | INPUT_MT_DROP_UNUSED);
	if (ret)
		return dev_err_probe(&spi->dev, ret, "input_mt_init_slots failed\n");

	ret = input_register_device(input);
	if (ret)
		return dev_err_probe(&spi->dev, ret, "input_register_device failed\n");

	if (follower) {
		ts->panel_follower.funcs = &ili9882n_panel_follower_funcs;
		ret = devm_drm_panel_add_follower(&spi->dev, &ts->panel_follower);
		if (ret)
			return dev_err_probe(&spi->dev, ret,
					     "failed to add DRM panel follower\n");
	} else {
		ts->report_enabled = true;
	}

	dev_info(&spi->dev, "registered %s (%ux%u, IRQ %d%s)\n",
		 input->name, ts->panel_w, ts->panel_h, spi->irq,
		 follower ? ", panel-follower" : "");
	return 0;
}

static void ili9882n_spi_remove(struct spi_device *spi)
{
	struct ili9882n_ts *ts = spi_get_drvdata(spi);

	cancel_work_sync(&ts->resume_work);
	ts->report_enabled = false;
}

static const struct spi_device_id ili9882n_spi_id[] = {
	{ "ili9882n-spi", 0 },
	{ }
};
MODULE_DEVICE_TABLE(spi, ili9882n_spi_id);

static const struct of_device_id ili9882n_of_match[] = {
	{ .compatible = "ilitek,ili9882n-spi" },
	{ }
};
MODULE_DEVICE_TABLE(of, ili9882n_of_match);

static struct spi_driver ili9882n_spi_driver = {
	.driver = {
		.name = "ili9882n-spi",
		.of_match_table = ili9882n_of_match,
	},
	.id_table = ili9882n_spi_id,
	.probe = ili9882n_spi_probe,
	.remove = ili9882n_spi_remove,
};
module_spi_driver(ili9882n_spi_driver);

MODULE_AUTHOR("Realme Narzo 30A Mainline Port");
MODULE_DESCRIPTION("Ilitek ILI9882N SPI TDDI Touchscreen Driver");
MODULE_LICENSE("GPL");
MODULE_FIRMWARE(ILI_DEFAULT_FW);
