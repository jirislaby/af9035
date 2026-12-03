// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * Copyright (c) 2013 Lubomir Rintel
 * Copyright (C) 2009 Antti Palosaari <crope@iki.fi>
 * Copyright (C) 2012 Antti Palosaari <crope@iki.fi>
 * Copyright (C) 2023 Jiri Slaby
 */

#include <linux/atomic.h>
#include <linux/delay.h>
#include <linux/debugfs.h>
#include <linux/firmware.h>
#include <linux/interrupt.h>
#include <linux/list.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/ratelimit.h>
#include <linux/slab.h>
#include <linux/unaligned.h>
#include <linux/usb.h>

#include <media/v4l2-device.h>
#include <media/v4l2-ctrls.h>
#include <media/v4l2-event.h>
#include <media/v4l2-ioctl.h>
#include <media/videobuf2-v4l2.h>
#include <media/videobuf2-vmalloc.h>

#include <sound/core.h>
#include <sound/initval.h>
#include <sound/ac97_codec.h>
#include <sound/control.h>
#include <sound/pcm_params.h>
#include <sound/tlv.h>

#include "blob.h"

#define USB_VID_DEXATEK		0x1d19

#define CMD_MEM_RD		0x00
#define CMD_MEM_WR		0x01
#define CMD_I2C_RD		0x02
#define CMD_I2C_WR		0x03
#define CMD_IR_GET		0x18
#define CMD_FW_DL		0x21
#define CMD_FW_QUERYINFO	0x22
#define CMD_FW_BOOT		0x23
#define CMD_FW_DL_BEGIN		0x24
#define CMD_FW_DL_END		0x25
#define CMD_FW_SCATTER_WR	0x29
#define CMD_GENERIC_I2C_RD	0x2a
#define CMD_GENERIC_I2C_WR	0x2b

/* endpoints: commands (bulk) and the video/audio stream (isochronous) */
#define EP_CMD_OUT		0x02
#define EP_CMD_IN		0x81
#define EP_STREAM_IN		0x86
#define EP_NUM(ep)		((ep) & USB_ENDPOINT_NUMBER_MASK)

/* AF9035 registers (the top byte is the mbox; 0x80 seems to be the OFDM part) */
#define REG_CHIP_VERSION	0x001222	/* version, type (2 bytes) */
#define REG_PRECHIP_VERSION	0x00384f
/* OFDM demodulator power (as the af9033 DVB driver puts it to sleep) */
#define REG_OFDM_SUSPEND	0x80004c	/* 1: request, reads 0 when done */
#define REG_OFDM_TRIGGER	0x800000
#define REG_OFDM_POWER		0x80fb24
#define  REG_OFDM_POWER_DOWN	BIT(3)

#define MAX_XFER_SIZE		64
#define USB_TIMEOUT		2000	/* ms */

#define WARM			0
#define COLD			1

#define DXGRAB_FIRMWARE "dxgrab-1d19-6105.fw"

#define STREAM_BUFS		15
#define STREAM_BUFS_PER_URB	32
#define STREAM_BUF_SIZE		3072

/* ~2.7 s of audio, so that userspace hiccups do not overrun it at once */
#define AUDIO_BUFFER		(512 * 1024)


#define AF_PACKET_SIZE		184
/* one field (720x288) and one frame (720x576) of 16bit UYVY */
#define AF_FIELD_SIZE		(720 * 2 * 288)
#define AF_FRAME_SIZE		(2 * AF_FIELD_SIZE)

struct dxgrab_buf {
	struct vb2_v4l2_buffer vb;
	struct list_head list;
};

struct dxgrab {
#define BUF_LEN 64
	u8 buf[BUF_LEN];
	u8 seq; /* packet sequence number */

	struct usb_interface *intf;
	unsigned running;

	struct v4l2_device v4l2_dev;
	struct video_device vdev;
	struct vb2_queue vb2q;
	/* V4L2_FIELD_INTERLACED (720x576) or V4L2_FIELD_ALTERNATE (720x288) */
	enum v4l2_field field_mode;

	atomic_t snd_stream;
	struct work_struct snd_trigger;
	bool snd_running; /* audio holds an dxgrab_start() reference */
	struct snd_card *snd;

	/* debugfs: decoder register access for experiments */
	struct dentry *debugfs;
	u16 dbg_reg;
	struct snd_pcm_substream *snd_substream;
	size_t snd_buffer_pos;
	size_t snd_period_pos;

	/* picture controls and audio volume, applied on each stream start */
	struct v4l2_ctrl_handler ctrl_handler;
	int brightness, contrast, saturation;
	unsigned int volume;
	bool audio_on;

	struct mutex vb2q_lock;
	struct mutex v4l2_lock;
	struct mutex usb_lock;
	struct mutex start_lock;

	atomic_t video_stream;
	void *stream_bufs[STREAM_BUFS];
	struct urb *urbs[STREAM_BUFS];
	bool urbs_submitted[STREAM_BUFS];

	/* List of videobuf2 buffers protected by a lock. */
	spinlock_t buflock;
	struct list_head bufs;
	void *cur_frame;
	struct dxgrab_buf *cur_buf;

	unsigned packet_buf_ptr;
	u8 packet_buf[AF_PACKET_SIZE];
	/* data were lost, looking for the packet boundaries again */
	bool resync;
	unsigned resync_skipped;
	/* expected position (row * PKTS_PER_LINE + index) of next video packet */
	unsigned next_pos;
	/* the first field after start is partial, do not count it */
	bool stats_armed;
	struct {
		unsigned fields, error_bufs, no_buf, missing, lost_frames,
			 resyncs, spliced, garbled, bad_hdr, bad_video,
			 all_fields, audio_bytes;
	} stats;
	/* last decoder ancillary data (4 user data words) and their changes */
	u8 anc[4];
	unsigned anc_changes;
	/* jiffies of the last field with video, 0 = none since start */
	unsigned long last_field;
	/*
	 * Signal detection: packets missing in the current field, and one bit
	 * per each of the last 16 fields: set if more than 4 lines were missing.
	 */
	unsigned field_missing;
	u16 bad_fields;
	bool signal;
	unsigned sequence;
	/* video packets in the current field and its field bit */
	unsigned vpkts;
	bool field, previous_field;
	/* interlaced: the buffer holds a top field, waiting for the bottom one */
	bool top_done;
	/* buffer being filled; filling_ok if it got the field from its start */
	struct dxgrab_buf *filling;
	bool filling_ok;
	/* video packets missing in the buffer being filled */
	unsigned filling_missing;
};

static int dxgrab_start(struct dxgrab *dx);
static void dxgrab_stop(struct dxgrab *dx);
static int af9035_sleep(struct dxgrab *dx);
static void get_buf_frame(struct dxgrab *dx);

/* =========================== FROM dvb_usb_urb.c =========================== */

static int af9035_rw(struct dxgrab *dx, u8 *wbuf, u16 wlen,
		     u8 *rbuf, u16 rlen)
{
	struct usb_device *udev = interface_to_usbdev(dx->intf);
        int ret, actual_length;

        if (!wbuf || !wlen) {
                dev_dbg(&udev->dev, "%s: failed=%d\n", __func__, -EINVAL);
                return -EINVAL;
        }

        //dev_dbg(&udev->dev, "%s: >>> %*ph\n", __func__, wlen, wbuf);

        ret = usb_bulk_msg(udev, usb_sndbulkpipe(udev, EP_NUM(EP_CMD_OUT)), wbuf, wlen,
			   &actual_length, USB_TIMEOUT);
        if (ret) {
                dev_err(&udev->dev, "%s: usb_bulk_msg() failed=%d\n",
                                KBUILD_MODNAME, ret);
                return ret;
        }
        if (actual_length != wlen) {
                dev_err(&udev->dev, "%s: usb_bulk_msg() write length=%d, actual=%d\n",
                        KBUILD_MODNAME, wlen, actual_length);
                return -EIO;
        }

        /* an answer is expected */
        if (rbuf && rlen) {
                ret = usb_bulk_msg(udev, usb_rcvbulkpipe(udev, EP_NUM(EP_CMD_IN)),
				   rbuf, rlen, &actual_length, USB_TIMEOUT);
                if (ret)
                        dev_err(&udev->dev,
                                        "%s: usb_bulk_msg() failed=%d\n",
                                        __func__, ret);

                /*dev_dbg(&udev->dev, "%s: <<< %*ph\n", __func__,
                                actual_length, rbuf);*/
        }

        return ret;
}

/* =========================== FROM af9035.c =========================== */

struct usb_req {
	u8  cmd;
	u8  mbox;
	u8  wlen;
	const u8  *wbuf;
	u8  rlen;
	u8  *rbuf;
};

static u16 af9035_checksum(const u8 *buf, size_t len)
{
	size_t i;
	u16 checksum = 0;

	for (i = 1; i < len; i++) {
		if (i % 2)
			checksum += buf[i] << 8;
		else
			checksum += buf[i];
	}
	checksum = ~checksum;

	return checksum;
}

static int af9035_ctrl_msg(struct dxgrab *state, struct usb_req *req)
{
#define REQ_HDR_LEN 4 /* send header size */
#define ACK_HDR_LEN 3 /* rece header size */
#define CHECKSUM_LEN 2
	struct usb_interface *intf = state->intf;
	int ret, wlen, rlen;
	u16 checksum, tmp_checksum;

	mutex_lock(&state->usb_lock);

	/* buffer overflow check */
	if (req->wlen > (BUF_LEN - REQ_HDR_LEN - CHECKSUM_LEN) ||
			req->rlen > (BUF_LEN - ACK_HDR_LEN - CHECKSUM_LEN)) {
		dev_err(&intf->dev, "too much data wlen=%d rlen=%d\n",
			req->wlen, req->rlen);
		ret = -EINVAL;
		goto exit;
	}

	state->buf[0] = REQ_HDR_LEN + req->wlen + CHECKSUM_LEN - 1;
	state->buf[1] = req->mbox;
	state->buf[2] = req->cmd;
	state->buf[3] = state->seq++;
	memcpy(&state->buf[REQ_HDR_LEN], req->wbuf, req->wlen);

	wlen = REQ_HDR_LEN + req->wlen + CHECKSUM_LEN;
	rlen = ACK_HDR_LEN + req->rlen + CHECKSUM_LEN;

	/* calc and add checksum */
	checksum = af9035_checksum(state->buf, state->buf[0] - 1);
	state->buf[state->buf[0] - 1] = (checksum >> 8);
	state->buf[state->buf[0] - 0] = (checksum & 0xff);

	/* no ack for these packets */
	if (req->cmd == CMD_FW_DL)
		rlen = 0;

	ret = af9035_rw(state, state->buf, wlen, state->buf, rlen);
	if (ret)
		goto exit;

	/* no ack for those packets */
	if (req->cmd == CMD_FW_DL)
		goto exit;

	/* verify checksum */
	checksum = af9035_checksum(state->buf, rlen - 2);
	tmp_checksum = (state->buf[rlen - 2] << 8) | state->buf[rlen - 1];
	if (tmp_checksum != checksum) {
		dev_err(&intf->dev, "command=%02x checksum mismatch (%04x != %04x)\n",
			req->cmd, tmp_checksum, checksum);
		ret = -EIO;
		goto exit;
	}

	/* check status */
	if (state->buf[2]) {
		/* fw returns status 1 when IR code was not received */
		if (req->cmd == CMD_IR_GET || state->buf[2] == 1) {
			ret = 1;
			goto exit;
		}

		dev_dbg(&intf->dev, "command=%02x failed fw error=%d\n",
			req->cmd, state->buf[2]);
		ret = -EIO;
		goto exit;
	}

	/* read request, copy returned data to return buf */
	if (req->rlen)
		memcpy(req->rbuf, &state->buf[ACK_HDR_LEN], req->rlen);
exit:
	mutex_unlock(&state->usb_lock);
	return ret;
}

/* write multiple registers */
static int af9035_wr_regs(struct dxgrab *state, u32 reg, const u8 *val, int len)
{
	struct usb_interface *intf = state->intf;
	u8 wbuf[MAX_XFER_SIZE];
	u8 mbox = (reg >> 16) & 0xff;
	struct usb_req req = { CMD_MEM_WR, mbox, 6 + len, wbuf, 0, NULL };

	if (6 + len > sizeof(wbuf)) {
		dev_warn(&intf->dev, "i2c wr: len=%d is too big!\n", len);
		return -EOPNOTSUPP;
	}

	wbuf[0] = len;
	wbuf[1] = 2;
	wbuf[2] = 0;
	wbuf[3] = 0;
	wbuf[4] = (reg >> 8) & 0xff;
	wbuf[5] = (reg >> 0) & 0xff;
	memcpy(&wbuf[6], val, len);

	return af9035_ctrl_msg(state, &req);
}

static int af9035_wr_i2c(struct dxgrab *state, u8 mbox, u8 bus, u8 addr,
			 const u8 *val, int len)
{
	u8 buf[MAX_XFER_SIZE];
	struct usb_req req = { CMD_GENERIC_I2C_WR, 0, 3 + len, buf, 0, NULL };

	req.mbox = mbox;
	buf[0] = len;
	buf[1] = bus;
	buf[2] = addr << 1;
	memcpy(&buf[3], val, len);
	return af9035_ctrl_msg(state, &req);
}

static int af9035_rd_i2c(struct dxgrab *state, u8 bus, u8 addr, u8 *val,
			 int len)
{
	u8 buf[] = { len, bus, addr << 1 };
	struct usb_req req = { CMD_GENERIC_I2C_RD, 0, sizeof(buf), buf, len, val };

	return af9035_ctrl_msg(state, &req);
}

/* the Micronas AVF 4910B video decoder: 16-bit registers with 16-bit values */
#define AVF_BUS			0x01
#define AVF_ADDR		0x41
#define AVF_REG_ID		0x0106	/* reads 0x008c */
#define  AVF_ID			0x008c

/*
 * Read a decoder register: write its address, then read the value, like the
 * vendor driver does. Both must not be interleaved with other decoder
 * accesses, hence start_lock.
 */
static int avf_write(struct dxgrab *dx, u16 reg, u16 val)
{
	u8 buf[4];
	int ret;

	lockdep_assert_held(&dx->start_lock);

	put_unaligned_be16(reg, buf);
	put_unaligned_be16(val, buf + 2);
	ret = af9035_wr_i2c(dx, 0, AVF_BUS, AVF_ADDR, buf, sizeof(buf));

	return ret > 0 ? -EIO : ret;
}

/* write consecutive registers (the decoder increments the address) */
static int avf_write_burst(struct dxgrab *dx, u16 reg,
				  const u16 *vals, unsigned int n)
{
	/* 2 address bytes + data must fit into one I2C write request */
	enum { MAX_WORDS = 24 };
	u8 buf[2 + 2 * MAX_WORDS];

	lockdep_assert_held(&dx->start_lock);

	while (n) {
		unsigned int words = min(n, MAX_WORDS);
		int ret;

		put_unaligned_be16(reg, buf);
		for (unsigned int i = 0; i < words; i++)
			put_unaligned_be16(vals[i], buf + 2 + 2 * i);

		ret = af9035_wr_i2c(dx, 0, AVF_BUS, AVF_ADDR, buf,
				    2 + 2 * words);
		if (ret)
			return ret > 0 ? -EIO : ret;

		reg += words;
		vals += words;
		n -= words;
	}

	return 0;
}

/*
 * The decoder maps each of Cr, Cb and Y (10-bit) through a transfer curve of
 * 33 points: a table of 16-bit registers. Brightness, contrast and saturation
 * are implemented by modifying the default curves.
 */
#define AVF_REG_LUT_CR		0x2081
#define AVF_REG_LUT_CB		0x20a2
#define AVF_REG_LUT_Y		0x20c3
#define AVF_LUT_SIZE		33
#define AVF_REG_VOLUME		0x183a	/* 0 - 0x8000, 0x4000 = 1.0 */
#define  AVF_VOLUME_DEFAULT	0x4000
#define  AVF_VOLUME_MAX		0x8000
#define AVF_REG_AUDIO		0x1800	/* 0 mutes the audio */
#define  AVF_AUDIO_ON		0x7300	/* as the vendor driver writes it */

/* the default Y curve, as the vendor driver writes it */
static const u16 avf_lut_y[AVF_LUT_SIZE] = {
	0x001, 0x022, 0x043, 0x064, 0x085, 0x0a6, 0x0c7, 0x0e8,
	0x109, 0x12a, 0x14b, 0x16c, 0x18d, 0x1ae, 0x1cf, 0x1f0,
	0x210, 0x231, 0x252, 0x273, 0x294, 0x2b5, 0x2d6, 0x2f7,
	0x318, 0x339, 0x35a, 0x37b, 0x39c, 0x3bd, 0x3de, 0x3ff,
	0x3ff,
};

/* the default Cr and Cb curves: gain 35/32 around 512 */
static int avf_lut_c(unsigned int i)
{
	return 35 * i - 48;
}

static int dxgrab_apply_picture(struct dxgrab *dx)
{
	u16 y[AVF_LUT_SIZE], c[AVF_LUT_SIZE];
	int ret;

	for (unsigned int i = 0; i < AVF_LUT_SIZE; i++) {
		/* contrast around black (64), brightness as an offset */
		y[i] = clamp(64 + (avf_lut_y[i] - 64) * dx->contrast / 128 +
			     2 * dx->brightness, 0, 0x3ff);
		/* saturation around the chroma zero (512) */
		c[i] = clamp(512 + (avf_lut_c(i) - 512) * dx->saturation /
			     128, 0, 0x3ff);
	}

	ret = avf_write_burst(dx, AVF_REG_LUT_Y, y, AVF_LUT_SIZE);
	if (!ret)
		ret = avf_write_burst(dx, AVF_REG_LUT_CB, c,
					     AVF_LUT_SIZE);
	if (!ret)
		ret = avf_write_burst(dx, AVF_REG_LUT_CR, c,
					     AVF_LUT_SIZE);

	return ret;
}

/*
 * The decoder runs 8051 code from RAM, mapped at 0x1000 (below, there is its
 * ROM). Register 0x8000 + n is the word at 0x1000 + 2n, bytes swapped.
 */
#define AVF_REG_SYS		0x0000	/* 0x0100: run (?) */
#define AVF_REG_MCU		0x0003	/* 1: hold the 8051 (?) */
#define AVF_REG_RAM(addr)	(0x8000 + ((addr) - 0x1000) / 2)

static int af9035_write_blob(struct dxgrab *dx,
			     const struct af9035_blob *blob, unsigned size);

/* load the 8051 code to the decoder and start it, as the vendor driver does */
static int avf_load_code(struct dxgrab *dx)
{
	int ret;

	ret = avf_write(dx, AVF_REG_MCU, 0x0001);
	if (!ret)
		ret = af9035_write_blob(dx, avf_code,
					ARRAY_SIZE(avf_code));
	/* 02 14 00 13 at 0x1000: ljmp 0x1400 (the startup code) */
	if (!ret)
		ret = avf_write(dx, AVF_REG_RAM(0x1000), 0x1402);
	if (!ret)
		ret = avf_write(dx, AVF_REG_RAM(0x1002), 0x1300);
	/* the mailbox polled by its main loop */
	if (!ret)
		ret = avf_write(dx, AVF_REG_RAM(0x2fec), 0x0080);
	if (!ret)
		ret = avf_write(dx, AVF_REG_RAM(0x2fe0), 0x0081);
	/* variables used by an interrupt handler */
	if (!ret)
		ret = avf_write(dx, AVF_REG_RAM(0x2eda), 0x0000);
	if (!ret)
		ret = avf_write(dx, AVF_REG_RAM(0x2ede), 0x0000);
	if (!ret)
		ret = avf_write(dx, AVF_REG_SYS, 0x0100);

	return ret;
}

static int dxgrab_apply_volume(struct dxgrab *dx)
{
	int ret = avf_write(dx, AVF_REG_VOLUME, dx->volume);

	if (!ret)
		ret = avf_write(dx, AVF_REG_AUDIO,
				       dx->audio_on ? AVF_AUDIO_ON : 0);

	return ret;
}

static int avf_read(struct dxgrab *dx, u16 reg, u16 *val)
{
	u8 addr[2], data[2];
	int ret;

	lockdep_assert_held(&dx->start_lock);

	put_unaligned_be16(reg, addr);
	ret = af9035_wr_i2c(dx, 0, AVF_BUS, AVF_ADDR, addr, sizeof(addr));
	if (ret)
		return ret < 0 ? ret : -EIO;

	ret = af9035_rd_i2c(dx, AVF_BUS, AVF_ADDR, data, sizeof(data));
	if (ret)
		return ret < 0 ? ret : -EIO;

	*val = get_unaligned_be16(data);

	return 0;
}

/* read multiple registers */
static int af9035_rd_regs(struct dxgrab *state, u32 reg, u8 *val, int len)
{
	u8 wbuf[] = { len, 2, 0, 0, (reg >> 8) & 0xff, reg & 0xff };
	u8 mbox = (reg >> 16) & 0xff;
	struct usb_req req = { CMD_MEM_RD, mbox, sizeof(wbuf), wbuf, len, val };

	return af9035_ctrl_msg(state, &req);
}

/* write single register */
static int af9035_wr_reg(struct dxgrab *state, u32 reg, u8 val)
{
	return af9035_wr_regs(state, reg, &val, 1);
}

/* read single register */
static int af9035_rd_reg(struct dxgrab *state, u32 reg, u8 *val)
{
	return af9035_rd_regs(state, reg, val, 1);
}

static int af9035_write_blob(struct dxgrab *dx,
			     const struct af9035_blob *blob, unsigned size)
{
	unsigned i;
	int ret;

	for (i = 0; i < size; i++) {
		if (blob[i].type == 0) {
			ret = af9035_wr_regs(dx, blob[i].reg, blob[i].data,
						 blob[i].len);
			if (ret) {
				dev_err(&dx->intf->dev,
					"%uth blob failed\n", i);
				return ret;
			}
		} else {
			ret = af9035_wr_i2c(dx, 0, blob[i].bus,
					    blob[i].addr, blob[i].data,
					    blob[i].len);
			if (ret) {
				dev_err(&dx->intf->dev,
					"%uth blob failed\n", i);
				return ret;
			}
		}
	}

	return 0;
}

static int af9035_identify_state(struct dxgrab *state)
{
	struct usb_interface *intf = state->intf;
	int ret;
	u8 prechip_version;
	u8 wbuf[1] = { 1 };
	u8 rbuf[4];
	struct usb_req req = { CMD_FW_QUERYINFO, 0, sizeof(wbuf), wbuf,
			sizeof(rbuf), rbuf };

	ret = af9035_rd_regs(state, REG_CHIP_VERSION, rbuf, 3);
	if (ret < 0)
		goto err;

	ret = af9035_rd_reg(state, REG_PRECHIP_VERSION, &prechip_version);
	if (ret < 0)
		goto err;

	dev_dbg(&intf->dev, "chip_version=%02x chip_type=%04x prechip_version=%02x\n",
		rbuf[0], rbuf[2] << 8 | rbuf[1], prechip_version);

	ret = af9035_ctrl_msg(state, &req);
	if (ret < 0)
		goto err;

	if (rbuf[0] || rbuf[1] || rbuf[2] || rbuf[3]) {
		dev_dbg(&intf->dev, "firmware version=%d.%d.%d.%d",
			rbuf[0], rbuf[1], rbuf[2], rbuf[3]);
		ret = WARM;
	} else
		ret = COLD;

	return ret;

err:
	dev_dbg(&intf->dev, "%s: failed=%d\n", __func__, ret);

	return ret;
}

static int af9035_download_firmware_old(struct dxgrab *state,
					const struct firmware *fw)
{
	struct usb_interface *intf = state->intf;
	int ret, i, j, len;
	u8 wbuf[1];
	struct usb_req req = { 0, 0, 0, NULL, 0, NULL };
	struct usb_req req_fw_dl = { CMD_FW_DL, 0, 0, wbuf, 0, NULL };
	u8 hdr_core;
	u16 hdr_addr, hdr_data_len, hdr_checksum;
#define MAX_DATA 58
#define HDR_SIZE 7

	/*
	 * Thanks to Daniel Glöckner <daniel-gl@gmx.net> about that info!
	 *
	 * byte 0: MCS 51 core
	 *  There are two inside the AF9035 (1=Link and 2=OFDM) with separate
	 *  address spaces
	 * byte 1-2: Big endian destination address
	 * byte 3-4: Big endian number of data bytes following the header
	 * byte 5-6: Big endian header checksum, apparently ignored by the chip
	 *  Calculated as ~(h[0]*256+h[1]+h[2]*256+h[3]+h[4]*256)
	 */

	for (i = fw->size; i > HDR_SIZE;) {
		hdr_core = fw->data[fw->size - i + 0];
		hdr_addr = fw->data[fw->size - i + 1] << 8;
		hdr_addr |= fw->data[fw->size - i + 2] << 0;
		hdr_data_len = fw->data[fw->size - i + 3] << 8;
		hdr_data_len |= fw->data[fw->size - i + 4] << 0;
		hdr_checksum = fw->data[fw->size - i + 5] << 8;
		hdr_checksum |= fw->data[fw->size - i + 6] << 0;

		dev_dbg(&intf->dev, "core=%d addr=%04x data_len=%d checksum=%04x\n",
			hdr_core, hdr_addr, hdr_data_len, hdr_checksum);

		if (((hdr_core != 1) && (hdr_core != 2)) ||
				(hdr_data_len > i)) {
			dev_dbg(&intf->dev, "bad firmware\n");
			break;
		}

		/* download begin packet */
		req.cmd = CMD_FW_DL_BEGIN;
		ret = af9035_ctrl_msg(state, &req);
		if (ret < 0)
			goto err;

		/* download firmware packet(s) */
		for (j = HDR_SIZE + hdr_data_len; j > 0; j -= MAX_DATA) {
			len = j;
			if (len > MAX_DATA)
				len = MAX_DATA;
			req_fw_dl.wlen = len;
			req_fw_dl.wbuf = (u8 *) &fw->data[fw->size - i +
					HDR_SIZE + hdr_data_len - j];
			ret = af9035_ctrl_msg(state, &req_fw_dl);
			if (ret < 0)
				goto err;
		}

		/* download end packet */
		req.cmd = CMD_FW_DL_END;
		ret = af9035_ctrl_msg(state, &req);
		if (ret < 0)
			goto err;

		i -= hdr_data_len + HDR_SIZE;

		dev_dbg(&intf->dev, "data uploaded=%zu\n", fw->size - i);
	}

	/* print warn if firmware is bad, continue and see what happens */
	if (i)
		dev_warn(&intf->dev, "bad firmware\n");

	return 0;

err:
	dev_dbg(&intf->dev, "failed=%d\n", ret);

	return ret;
}

static int af9035_download_firmware(struct dxgrab *state,
				    const struct firmware *fw)
{
	struct usb_interface *intf = state->intf;
	int ret;
	u8 wbuf[1];
	u8 rbuf[4];
	struct usb_req req = { 0, 0, 0, NULL, 0, NULL };
	struct usb_req req_fw_ver = { CMD_FW_QUERYINFO, 0, 1, wbuf, 4, rbuf };

	if (fw->data[0] != 0x01)
		return -EINVAL;

	ret = af9035_download_firmware_old(state, fw);
	if (ret < 0)
		goto err;

	/* firmware loaded, request boot */
	req.cmd = CMD_FW_BOOT;
	ret = af9035_ctrl_msg(state, &req);
	if (ret < 0)
		goto err;

	/* ensure firmware starts */
	wbuf[0] = 1;
	ret = af9035_ctrl_msg(state, &req_fw_ver);
	if (ret < 0)
		goto err;

	if (!(rbuf[0] || rbuf[1] || rbuf[2] || rbuf[3])) {
		dev_err(&intf->dev, "firmware did not run\n");
		ret = -ENODEV;
		goto err;
	}

	dev_dbg(&intf->dev, "firmware version=%d.%d.%d.%d\n", rbuf[0], rbuf[1], rbuf[2], rbuf[3]);

	return 0;

err:
	dev_dbg(&intf->dev, "%s: failed=%d\n", __func__, ret);

	return ret;
}

/* =========================== V4L =========================== */

static unsigned dxgrab_image_size(enum v4l2_field field)
{
	return field == V4L2_FIELD_ALTERNATE ? AF_FIELD_SIZE : AF_FRAME_SIZE;
}

static int dxgrab_queue_setup(struct vb2_queue *vq,
			     unsigned int *nbuffers,
			     unsigned int *nplanes, unsigned int sizes[],
			     struct device *alloc_devs[])
{
	struct dxgrab *dx = vb2_get_drv_priv(vq);
	unsigned size = dxgrab_image_size(dx->field_mode);

	if (*nplanes)
		return sizes[0] < size ? -EINVAL : 0;

	*nplanes = 1;
	sizes[0] = size;

	return 0;
}

static void dxgrab_buf_queue(struct vb2_buffer *vb)
{
	struct vb2_v4l2_buffer *vbuf = to_vb2_v4l2_buffer(vb);
	struct dxgrab *dx = vb2_get_drv_priv(vb->vb2_queue);
	struct dxgrab_buf *buf = container_of(vbuf, struct dxgrab_buf, vb);
	unsigned long flags;

	if (dx->intf == NULL) {
		vb2_buffer_done(vb, VB2_BUF_STATE_ERROR);
		return;
	}

	spin_lock_irqsave(&dx->buflock, flags);
	list_add_tail(&buf->list, &dx->bufs);
	spin_unlock_irqrestore(&dx->buflock, flags);
}

static void dxgrab_reclaim_buffers(struct dxgrab *dx,
				   enum vb2_buffer_state state)
{
	unsigned long flags;

	spin_lock_irqsave(&dx->buflock, flags);
	dx->cur_buf = dx->cur_frame = NULL;
	dx->filling = NULL;
	dx->top_done = false;
	while (!list_empty(&dx->bufs)) {
		struct dxgrab_buf *buf = list_first_entry(&dx->bufs,
				struct dxgrab_buf, list);
		vb2_buffer_done(&buf->vb.vb2_buf, state);
		list_del(&buf->list);
	}
	spin_unlock_irqrestore(&dx->buflock, flags);
}

static void dxgrab_kill_urbs(struct dxgrab *dx)
{
        for (unsigned i = 0; i < STREAM_BUFS; i++) {
		if (!dx->urbs_submitted[i])
			continue;
                usb_kill_urb(dx->urbs[i]);
		dx->urbs_submitted[i] = false;
        }
}

static int dxgrab_submit_urbs(struct dxgrab *dx)
{
	int ret;

        for (unsigned i = 0; i < STREAM_BUFS; i++) {
                ret = usb_submit_urb(dx->urbs[i], GFP_KERNEL);
                if (ret) {
                        dev_err(&dx->intf->dev,
                                        "%s: could not submit urb no. %d - get them all back\n",
                                        __func__, i);
                        dxgrab_kill_urbs(dx);
                        return ret;
                }
		dx->urbs_submitted[i] = true;
        }

	return 0;
}

static int dxgrab_start_streaming(struct vb2_queue *vq, unsigned int count)
{
	struct dxgrab *dx = vb2_get_drv_priv(vq);
	int ret;

	ret = dxgrab_start(dx);
	if (ret)
		goto err;

	atomic_set(&dx->video_stream, 1);

	return 0;
err:
	dxgrab_reclaim_buffers(dx, VB2_BUF_STATE_QUEUED);
	return ret;
}

static void dxgrab_stop_streaming(struct vb2_queue *vq)
{
	struct dxgrab *dx = vb2_get_drv_priv(vq);

	atomic_set(&dx->video_stream, 0);
	dxgrab_stop(dx);
	dxgrab_reclaim_buffers(dx, VB2_BUF_STATE_ERROR);
}

static const struct vb2_ops dxgrab_vb2_ops = {
	.queue_setup = dxgrab_queue_setup,
	.buf_queue = dxgrab_buf_queue,
	.start_streaming = dxgrab_start_streaming,
	.stop_streaming = dxgrab_stop_streaming,
};

static void dxgrab_release(struct v4l2_device *v4l2_dev)
{
	struct dxgrab *dx = container_of(v4l2_dev, struct dxgrab, v4l2_dev);

	v4l2_device_unregister(&dx->v4l2_dev);
	v4l2_ctrl_handler_free(&dx->ctrl_handler);
	kfree(dx);
}

static const struct v4l2_file_operations dxgrab_fops = {
	.owner = THIS_MODULE,
	.unlocked_ioctl = video_ioctl2,
	.mmap = vb2_fop_mmap,
	.open = v4l2_fh_open,
	.release = vb2_fop_release,
	.poll = vb2_fop_poll,
};

static int dxgrab_querycap(struct file *file, void *priv,
			   struct v4l2_capability *cap)
{
        struct dxgrab *dev = video_drvdata(file);

        strscpy(cap->driver, KBUILD_MODNAME, sizeof(cap->driver));
        strscpy(cap->card, "Dexatek USB video grabber", sizeof(cap->card));
        usb_make_path(interface_to_usbdev(dev->intf), cap->bus_info,
			sizeof(cap->bus_info));

        return 0;
}

/*
 * Is there a signal? Only known while streaming: without a signal, the
 * decoder still sends fields, but tens of lines are missing in each of them
 * (and with a signal, almost none). Returns -ENODATA when not streaming.
 */
static int dxgrab_has_signal(struct dxgrab *dx)
{
	unsigned long last = READ_ONCE(dx->last_field);

	if (!READ_ONCE(dx->running) || !last)
		return -ENODATA;

	if (time_after(jiffies, last + msecs_to_jiffies(200)))
		return 0;

	return READ_ONCE(dx->signal);
}

static int dxgrab_enum_input(struct file *file, void *priv,
			     struct v4l2_input *i)
{
        struct dxgrab *dev = video_drvdata(file);

	if (i->index > 0)
		return -EINVAL;

	strscpy(i->name, "Composite", sizeof(i->name));
        i->type = V4L2_INPUT_TYPE_CAMERA;
        i->std = dev->vdev.tvnorms;
	if (!dxgrab_has_signal(dev))
		i->status = V4L2_IN_ST_NO_SIGNAL;

        return 0;
}

static int dxgrab_enum_fmt_vid_cap(struct file *file, void  *priv,
				   struct v4l2_fmtdesc *f)
{
        if (f->index > 0)
                return -EINVAL;

        f->pixelformat = V4L2_PIX_FMT_UYVY;

        return 0;
}

static void dxgrab_fill_fmt(struct v4l2_pix_format *pix,
			    enum v4l2_field field)
{
	pix->width = 720;
	pix->height = field == V4L2_FIELD_ALTERNATE ? 576 / 2 : 576;
	pix->pixelformat = V4L2_PIX_FMT_UYVY;
	pix->field = field;
	pix->bytesperline = 720 * 2;
	pix->sizeimage = pix->bytesperline * pix->height;
	/* analog SDTV digitized according to BT.601 */
	pix->colorspace = V4L2_COLORSPACE_SMPTE170M;
	pix->ycbcr_enc = V4L2_YCBCR_ENC_601;
	pix->quantization = V4L2_QUANTIZATION_LIM_RANGE;
	pix->xfer_func = V4L2_XFER_FUNC_709;
}

static int dxgrab_g_fmt_vid_cap(struct file *file, void *priv,
				struct v4l2_format *f)
{
	struct dxgrab *dx = video_drvdata(file);

	dxgrab_fill_fmt(&f->fmt.pix, dx->field_mode);

	return 0;
}

static int dxgrab_try_fmt_vid_cap(struct file *file, void *priv,
				  struct v4l2_format *f)
{
	struct v4l2_pix_format *pix = &f->fmt.pix;
	bool alternate = pix->field == V4L2_FIELD_ALTERNATE ||
		(pix->field == V4L2_FIELD_ANY && pix->height &&
		 pix->height <= 576 / 2);

	dxgrab_fill_fmt(pix, alternate ? V4L2_FIELD_ALTERNATE :
			V4L2_FIELD_INTERLACED);

	return 0;
}

static int dxgrab_s_fmt_vid_cap(struct file *file, void *priv,
				struct v4l2_format *f)
{
	struct dxgrab *dx = video_drvdata(file);

	dxgrab_try_fmt_vid_cap(file, priv, f);

	if (vb2_is_busy(&dx->vb2q))
		return f->fmt.pix.field == dx->field_mode ? 0 : -EBUSY;

	dx->field_mode = f->fmt.pix.field;

	return 0;
}

/* 25 frames/s, or 50 fields/s in the alternate mode; it cannot be changed */
static int dxgrab_g_parm(struct file *file, void *priv,
			 struct v4l2_streamparm *parm)
{
	struct dxgrab *dx = video_drvdata(file);
	struct v4l2_captureparm *cp = &parm->parm.capture;

	if (parm->type != V4L2_BUF_TYPE_VIDEO_CAPTURE)
		return -EINVAL;

	memset(cp, 0, sizeof(*cp));
	cp->capability = V4L2_CAP_TIMEPERFRAME;
	cp->timeperframe.numerator = 1;
	cp->timeperframe.denominator =
		dx->field_mode == V4L2_FIELD_ALTERNATE ? 50 : 25;

	return 0;
}

static int dxgrab_g_std(struct file *file, void *priv, v4l2_std_id *norm)
{
	*norm = V4L2_STD_625_50;

	return 0;
}

static int dxgrab_s_std(struct file *file, void *priv, v4l2_std_id norm)
{
	/* the core already masked norm with tvnorms and rejected the rest */
	return 0;
}

static int dxgrab_g_input(struct file *file, void *priv, unsigned int *i)
{
	*i = 0;
	return 0;
}

static int dxgrab_s_input(struct file *file, void *priv, unsigned int i)
{
	return i ? -EINVAL : 0;
}

static int dxgrab_log_status(struct file *file, void *priv)
{
	struct dxgrab *dx = video_drvdata(file);
	typeof(dx->stats) *st = &dx->stats;

	mutex_lock(&dx->start_lock);
	if (!dx->intf) {
		mutex_unlock(&dx->start_lock);
		return -ENODEV;
	}

	v4l2_info(&dx->v4l2_dev, "streaming: %u user(s)\n",
		  dx->running);
	if (dx->running) {
		if (dx->last_field)
			v4l2_info(&dx->v4l2_dev, "last field: %u ms ago\n",
				  jiffies_to_msecs(jiffies - dx->last_field));
		else
			v4l2_info(&dx->v4l2_dev, "last field: none yet\n");
		v4l2_info(&dx->v4l2_dev, "signal: %s (bad fields %.4x)\n",
			  dxgrab_has_signal(dx) > 0 ? "yes" : "no",
			  dx->bad_fields);
		v4l2_info(&dx->v4l2_dev,
			  "decoder ancillary data: %*ph (%u changes)\n",
			  (int)sizeof(dx->anc), dx->anc,
			  dx->anc_changes);
	}
	mutex_unlock(&dx->start_lock);

	v4l2_ctrl_handler_log_status(&dx->ctrl_handler,
				     dx->v4l2_dev.name);
	v4l2_info(&dx->v4l2_dev,
		  "buffers: %u done, %u with errors, %u fields without a buffer\n",
		  st->fields, st->error_bufs, st->no_buf);
	v4l2_info(&dx->v4l2_dev,
		  "stream: %u missing video packets, %u lost isoc frames, %u resyncs, %u spliced, %u garbled, %u bad headers, %u bad video packets\n",
		  st->missing, st->lost_frames, st->resyncs, st->spliced,
		  st->garbled, st->bad_hdr, st->bad_video);
	/* the device sends 960 stereo S16 samples (3840 bytes) per field */
	v4l2_info(&dx->v4l2_dev,
		  "audio: %u bytes in %u fields (%u expected)\n",
		  st->audio_bytes, st->all_fields, st->all_fields * 3840);

	return 0;
}

static int dxgrab_subscribe_event(struct v4l2_fh *fh,
				  const struct v4l2_event_subscription *sub)
{
	if (sub->type == V4L2_EVENT_SOURCE_CHANGE)
		return v4l2_src_change_event_subscribe(fh, sub);

	return v4l2_ctrl_subscribe_event(fh, sub);
}

static const struct v4l2_ioctl_ops dxgrab_ioctl_ops = {
	.vidioc_querycap = dxgrab_querycap,
	.vidioc_enum_input = dxgrab_enum_input,
	.vidioc_enum_fmt_vid_cap = dxgrab_enum_fmt_vid_cap,
	.vidioc_g_fmt_vid_cap = dxgrab_g_fmt_vid_cap,
	.vidioc_try_fmt_vid_cap = dxgrab_try_fmt_vid_cap,
	.vidioc_s_fmt_vid_cap = dxgrab_s_fmt_vid_cap,
	.vidioc_g_parm = dxgrab_g_parm,
	.vidioc_s_parm = dxgrab_g_parm,
	.vidioc_g_std = dxgrab_g_std,
	.vidioc_s_std = dxgrab_s_std,
	.vidioc_g_input = dxgrab_g_input,
	.vidioc_s_input = dxgrab_s_input,
	.vidioc_log_status = dxgrab_log_status,
	.vidioc_subscribe_event = dxgrab_subscribe_event,
	.vidioc_unsubscribe_event = v4l2_event_unsubscribe,

	.vidioc_reqbufs = vb2_ioctl_reqbufs,
	.vidioc_prepare_buf = vb2_ioctl_prepare_buf,
	.vidioc_querybuf = vb2_ioctl_querybuf,
	.vidioc_create_bufs = vb2_ioctl_create_bufs,
	.vidioc_qbuf = vb2_ioctl_qbuf,
	.vidioc_expbuf = vb2_ioctl_expbuf,
	.vidioc_dqbuf = vb2_ioctl_dqbuf,
	.vidioc_streamon = vb2_ioctl_streamon,
	.vidioc_streamoff = vb2_ioctl_streamoff,
};

static int dxgrab_s_ctrl(struct v4l2_ctrl *ctrl)
{
	struct dxgrab *dx = container_of(ctrl->handler, struct dxgrab,
					     ctrl_handler);
	int ret = 0;

	mutex_lock(&dx->start_lock);
	switch (ctrl->id) {
	case V4L2_CID_BRIGHTNESS:
		dx->brightness = ctrl->val;
		break;
	case V4L2_CID_CONTRAST:
		dx->contrast = ctrl->val;
		break;
	case V4L2_CID_SATURATION:
		dx->saturation = ctrl->val;
		break;
	default:
		ret = -EINVAL;
		break;
	}
	/* otherwise applied on stream start */
	if (!ret && dx->running && dx->intf)
		ret = dxgrab_apply_picture(dx);
	mutex_unlock(&dx->start_lock);

	return ret;
}

static const struct v4l2_ctrl_ops dxgrab_ctrl_ops = {
	.s_ctrl = dxgrab_s_ctrl,
};

static int dxgrab_ctrls_init(struct dxgrab *dx)
{
	struct v4l2_ctrl_handler *hdl = &dx->ctrl_handler;

	dx->brightness = 0;
	dx->contrast = 128;
	dx->saturation = 128;
	/* the ALSA control is created later, but streaming may start sooner */
	dx->volume = AVF_VOLUME_DEFAULT;
	dx->audio_on = true;

	v4l2_ctrl_handler_init(hdl, 3);
	v4l2_ctrl_new_std(hdl, &dxgrab_ctrl_ops, V4L2_CID_BRIGHTNESS,
			  -128, 127, 1, dx->brightness);
	v4l2_ctrl_new_std(hdl, &dxgrab_ctrl_ops, V4L2_CID_CONTRAST,
			  0, 255, 1, dx->contrast);
	v4l2_ctrl_new_std(hdl, &dxgrab_ctrl_ops, V4L2_CID_SATURATION,
			  0, 255, 1, dx->saturation);

	return hdl->error;
}

static int dxgrab_video_init(struct dxgrab *dx)
{
	struct usb_interface *intf = dx->intf;
	int ret;

	atomic_set(&dx->video_stream, 0);
	dx->field_mode = V4L2_FIELD_INTERLACED;

	/* videobuf2 structure */
	dx->vb2q.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
	dx->vb2q.io_modes = VB2_MMAP | VB2_USERPTR | VB2_DMABUF;
	dx->vb2q.drv_priv = dx;
	dx->vb2q.buf_struct_size = sizeof(struct dxgrab_buf);
	dx->vb2q.ops = &dxgrab_vb2_ops;
	dx->vb2q.mem_ops = &vb2_vmalloc_memops;
	dx->vb2q.timestamp_flags = V4L2_BUF_FLAG_TIMESTAMP_MONOTONIC;
	dx->vb2q.lock = &dx->vb2q_lock;
	/* 50 fields per second, give userspace some slack */
	dx->vb2q.min_reqbufs_allocation = 4;
	ret = vb2_queue_init(&dx->vb2q);
	if (ret < 0) {
		dev_err(&intf->dev, "Could not initialize videobuf2 queue\n");
		goto err;
	}

	ret = dxgrab_ctrls_init(dx);
	if (ret) {
		dev_err(&intf->dev, "Could not create controls\n");
		goto err_ctrls;
	}

	dx->v4l2_dev.release = dxgrab_release;
	dx->v4l2_dev.ctrl_handler = &dx->ctrl_handler;
	ret = v4l2_device_register(&intf->dev, &dx->v4l2_dev);
	if (ret < 0) {
		dev_err(&intf->dev, "Could not register v4l2 device\n");
		goto err_ctrls;
	}

	/* Video structure */
	strscpy(dx->vdev.name, KBUILD_MODNAME, sizeof(dx->vdev.name));
	dx->vdev.v4l2_dev = &dx->v4l2_dev;
	dx->vdev.release = video_device_release_empty;
	dx->vdev.fops = &dxgrab_fops;
	dx->vdev.ioctl_ops = &dxgrab_ioctl_ops;
	dx->vdev.tvnorms = V4L2_STD_625_50;
	dx->vdev.queue = &dx->vb2q;
	dx->vdev.lock = &dx->v4l2_lock;
	dx->vdev.device_caps = V4L2_CAP_VIDEO_CAPTURE | V4L2_CAP_STREAMING;
	video_set_drvdata(&dx->vdev, dx);
	ret = video_register_device(&dx->vdev, VFL_TYPE_VIDEO, -1);
	if (ret < 0) {
		dev_warn(&intf->dev, "Could not register video device\n");
		goto err_v4l2;
	}

	return 0;
err_v4l2:
	v4l2_device_unregister(&dx->v4l2_dev);
err_ctrls:
	v4l2_ctrl_handler_free(&dx->ctrl_handler);
err:
	return ret;
}

static void dxgrab_video_free(struct dxgrab *dx)
{
	vb2_video_unregister_device(&dx->vdev);
	v4l2_device_disconnect(&dx->v4l2_dev);

	v4l2_device_put(&dx->v4l2_dev);
}

/* =========================== FRAME decode =========================== */

/*
 * Packet header, 32 bits, big endian:
 *  31:24  0xfa
 *  23:20  payload size in 4-byte words, bits 3:0
 *  19:17  index of the packet within the line (0-7, 8 x 180 B = 1440 B)
 *     16  always 0
 *  15:11  line number, bits 4:0
 *     10  field (BT.656 F bit): 0 = field 1 (top), 1 = field 2 (bottom)
 *   9:8   payload size in 4-byte words, bits 5:4
 *   7:4   packet type (TYPE_*)
 *   3:0   line number, bits 8:5
 */
struct af9035_packet {
	union {
		u8 FA;
		__be32 val;
	};
	u8 data[];
} __packed;

#define HEADER_FA(val)		(((val) >> 24) & 0xff)
#define HEADER_PKT_IDX(val)	(((val) >> 17) & 0x7)
#define HEADER_FIELD(val)	(((val) >> 10) & 0x1)
#define HEADER_TYPE(val)	(((val) >>  4) & 0xf)

static inline unsigned HEADER_SIZE(const u32 val)
{
	return (((val >> 8) & 0x3) << 6) | (((val >> 20) & 0xf) << 2);
}

static inline unsigned HEADER_LINE(const u32 val)
{
	return ((val & 0xf) << 5) | ((val >> 11) & 0x1f);
}

/*
 * The type is a "thermometer" code, i.e. the bits are not independent flags.
 */
enum {
	/*
	 * Once per field after the audio: a 32-bit LE field counter. Sometimes
	 * the header claims 4 bytes, but the payload is missing.
	 */
	TYPE_COUNTER	= 0x0,
	TYPE_VIDEO	= 0x8, /* active video line, UYVY */
	TYPE_AUDIO	= 0xc, /* S16_LE, 48 kHz, stereo */
	TYPE_VBI	= 0xe, /* vertical blanking line (raw samples) */
	/*
	 * BT.656 ancillary data packet, one before each VBI line: 00 ff ff,
	 * DID, DBN, DC, user data, checksum, filler.
	 */
	TYPE_ANC	= 0xf,
};

#define VIDEO_PKT_SIZE		180
#define LINE_BYTES		(720 * 2)
#define PKTS_PER_LINE		(LINE_BYTES / VIDEO_PKT_SIZE)
#define FIELD_LINES		288

/*
 * Active video is on lines 23-310 in field 0 and 24-311 in field 1. That is
 * the 625-line BT.656 numbering (field 2 being 336-623, counted from 313).
 */
static inline unsigned first_active_line(unsigned field)
{
	return 23 + field;
}

/*
 * Is it a sane header? Used to find the packet boundaries again after data
 * were lost: 0xfa alone appears in the payload too often.
 */
static bool header_ok(u32 val)
{
	unsigned size = HEADER_SIZE(val);

	if (HEADER_FA(val) != 0xfa || (val & BIT(16)))
		return false;

	switch (HEADER_TYPE(val)) {
	case TYPE_VIDEO:
	case TYPE_VBI:
		return size == VIDEO_PKT_SIZE &&
			HEADER_PKT_IDX(val) < PKTS_PER_LINE &&
			HEADER_LINE(val) < 2 * FIELD_LINES;
	case TYPE_AUDIO:
		return size && size <= VIDEO_PKT_SIZE;
	case TYPE_ANC:
		return size == 12;
	case TYPE_COUNTER:
		return size == 4;
	}

	return false;
}

/*
 * Find a header to resync to: a sane one (but not a counter, its payload may
 * be missing) followed by another 0xfa. Returns the offset to skip to, or len
 * if nothing was found. Clears ->resync when found.
 */
static unsigned resync_scan(struct dxgrab *dx, const u8 *data,
			    unsigned len)
{
	for (unsigned off = 0; off + 4 <= len; off++) {
		unsigned next;
		u32 val;

		if (data[off] != 0xfa)
			continue;

		val = get_unaligned_be32(&data[off]);
		next = off + 4 + HEADER_SIZE(val);
		if (!header_ok(val) || HEADER_TYPE(val) == TYPE_COUNTER ||
		    next >= len || data[next] != 0xfa)
			continue;

		dx->resync = false;
		return off;
	}

	return len;
}

/*
 * Is @next the header expected two packets after @val? I.e. the same type
 * (video or VBI) and field, and the packet position (line * 8 + index)
 * increased by two.
 */
static bool header_is_second_next(u32 val, u32 next)
{
	unsigned type = HEADER_TYPE(val);

	if ((type != TYPE_VIDEO && type != TYPE_VBI) || !header_ok(next) ||
	    HEADER_TYPE(next) != type || HEADER_FIELD(next) != HEADER_FIELD(val))
		return false;

	return HEADER_LINE(next) * PKTS_PER_LINE + HEADER_PKT_IDX(next) ==
		HEADER_LINE(val) * PKTS_PER_LINE + HEADER_PKT_IDX(val) + 2;
}

/* data were lost: drop the partial packet and find the boundaries again */
static void demux_lost(struct dxgrab *dx)
{
	dx->packet_buf_ptr = 0;
	if (!dx->resync) {
		dx->resync = true;
		dx->resync_skipped = 0;
		if (dx->stats_armed)
			dx->stats.resyncs++;
	}
}

static void copy_to_local(struct dxgrab *dx, const uint8_t *isoc_data,
			  unsigned to_copy)
{
	if (WARN_ON_ONCE(dx->packet_buf_ptr + to_copy >
			 sizeof(dx->packet_buf)))
		to_copy = sizeof(dx->packet_buf) - dx->packet_buf_ptr;

	memmove(dx->packet_buf + dx->packet_buf_ptr, isoc_data,
		to_copy);
	dx->packet_buf_ptr += to_copy;
}

static void write_audio(struct dxgrab *chip, const uint8_t *data,
			unsigned size)
{
        struct snd_pcm_substream *substream = chip->snd_substream;
        struct snd_pcm_runtime *runtime = substream->runtime;
        size_t frame_bytes, chunk_length, buffer_pos, period_pos;
        bool period_elapsed = false;
        unsigned long flags;

	frame_bytes = runtime->frame_bits >> 3;
	chunk_length = size / frame_bytes;
	buffer_pos = chip->snd_buffer_pos;
	period_pos = chip->snd_period_pos;

	if (buffer_pos + chunk_length >= runtime->buffer_size) {
		size_t cnt = (runtime->buffer_size - buffer_pos) * frame_bytes;
		memcpy(runtime->dma_area + buffer_pos * frame_bytes, data, cnt);
		memcpy(runtime->dma_area, data + cnt,
		       chunk_length * frame_bytes - cnt);
	} else {
		memcpy(runtime->dma_area + buffer_pos * frame_bytes,
		       data, chunk_length * frame_bytes);
	}

	buffer_pos = (buffer_pos + chunk_length) % runtime->buffer_size;
	period_pos += chunk_length;
	if (period_pos >= runtime->period_size) {
		period_pos -= runtime->period_size;
		period_elapsed = true;
	}

	/*dev_dbg(&chip->intf->dev, "%s: size=%u fr=%zu ch=%zu (sz=%lu) bpos=%zu->%zu ppos=%zu->%zu (sz=%lu) pelps=%u\n",
		__func__, size, frame_bytes, chunk_length, runtime->buffer_size,
		chip->snd_buffer_pos, buffer_pos, chip->snd_period_pos,
		period_pos, runtime->period_size, period_elapsed);*/

	snd_pcm_stream_lock_irqsave(substream, flags);
	chip->snd_buffer_pos = buffer_pos;
	chip->snd_period_pos = period_pos;

	if (period_elapsed)
		snd_pcm_period_elapsed_under_stream_lock(substream);
	snd_pcm_stream_unlock_irqrestore(substream, flags);
}

static void end_of_field(struct dxgrab *dx);

/* offset of the packet at @pos (row * PKTS_PER_LINE + index) in the buffer */
static unsigned video_offset(struct dxgrab *dx, unsigned field,
			     unsigned pos)
{
	unsigned row = pos / PKTS_PER_LINE, idx = pos % PKTS_PER_LINE;

	/* weave: the top field (0) goes to even lines, the bottom to odd */
	if (dx->field_mode != V4L2_FIELD_ALTERNATE)
		row = row * 2 + field;

	return row * LINE_BYTES + idx * VIDEO_PKT_SIZE;
}

/*
 * Packets in [from, to) of the current field are missing (lost, or never
 * sent). Count them and hide them by copying the same part of the line above,
 * so that neither stale data nor zeroes (green) show up.
 */
static void missing_video(struct dxgrab *dx, unsigned from, unsigned to)
{
	unsigned field = dx->field;

	if (from >= to)
		return;

	dx->field_missing += to - from;

	if (dx->stats_armed) {
		dx->stats.missing += to - from;
		dev_dbg_ratelimited(&dx->intf->dev,
				    "missing video packets: field %u, line %u idx %u - line %u idx %u\n",
				    field, from / PKTS_PER_LINE, from % PKTS_PER_LINE,
				    (to - 1) / PKTS_PER_LINE,
				    (to - 1) % PKTS_PER_LINE);
	}

	if (!atomic_read(&dx->video_stream) || !dx->cur_frame ||
	    dx->filling != dx->cur_buf)
		return;

	dx->filling_missing += to - from;

	for (unsigned pos = max(from, PKTS_PER_LINE); pos < to; pos++)
		memcpy(dx->cur_frame + video_offset(dx, field, pos),
		       dx->cur_frame +
		       video_offset(dx, field, pos - PKTS_PER_LINE),
		       VIDEO_PKT_SIZE);
}

static void put_video(struct dxgrab *dx, u32 val, const u8 *data,
		      unsigned size)
{
	unsigned field = HEADER_FIELD(val);
	unsigned row = HEADER_LINE(val) - first_active_line(field);
	unsigned idx = HEADER_PKT_IDX(val);
	bool interlaced = dx->field_mode != V4L2_FIELD_ALTERNATE;

	BUILD_BUG_ON(FIELD_LINES * LINE_BYTES != AF_FIELD_SIZE);

	if (size != VIDEO_PKT_SIZE || row >= FIELD_LINES ||
	    idx >= PKTS_PER_LINE) {
		if (dx->stats_armed)
			dx->stats.bad_video++;
		dx->field_missing++;
		dev_dbg_ratelimited(&dx->intf->dev,
				    "%s: bad video packet val=%.8x\n",
				    __func__, val);
		return;
	}

	/* the VBI in between was lost (it is only ~1.2 ms long) */
	if (dx->vpkts && dx->field != field) {
		dev_dbg_ratelimited(&dx->intf->dev,
				    "%s: field changed without VBI\n", __func__);
		end_of_field(dx);
	}

	if (!dx->vpkts)
		dx->next_pos = 0;
	dx->vpkts++;
	dx->field = field;

	if (atomic_read(&dx->video_stream) && dx->cur_frame &&
	    dx->filling != dx->cur_buf) {
		/*
		 * A fresh buffer is fine only if it gets the field (or the
		 * frame, i.e. the top field when interlacing) from the start.
		 */
		dx->filling = dx->cur_buf;
		dx->filling_ok = !row && !idx && (!interlaced || !field);
		dx->filling_missing = 0;
	}

	missing_video(dx, dx->next_pos, row * PKTS_PER_LINE + idx);
	dx->next_pos = max(dx->next_pos, row * PKTS_PER_LINE + idx + 1);

	if (!atomic_read(&dx->video_stream) || !dx->cur_frame)
		return;

	memcpy(dx->cur_frame +
	       video_offset(dx, field, row * PKTS_PER_LINE + idx),
	       data, size);
}

/*
 * Without a signal, the decoder still sends fields, but tens of lines are
 * missing in each of them (and with a signal, almost none). Lost if more than
 * 8 of the last 16 fields were bad, back if at most 4 were. Notify userspace
 * of the changes.
 */
static void dxgrab_update_signal(struct dxgrab *dx)
{
	static const struct v4l2_event ev = {
		.type = V4L2_EVENT_SOURCE_CHANGE,
		.u.src_change.changes = V4L2_EVENT_SRC_CH_RESOLUTION,
	};
	unsigned int bad = hweight16(dx->bad_fields);
	bool signal = dx->signal;

	if (signal && bad > 8)
		signal = false;
	else if (!signal && bad <= 4)
		signal = true;

	if (signal == dx->signal)
		return;

	WRITE_ONCE(dx->signal, signal);
	dev_dbg(&dx->intf->dev, "signal %s\n", signal ? "back" : "lost");
	v4l2_event_queue(&dx->vdev, &ev);
}

/*
 * An interlaced frame got only one field: fill the lines of the other one by
 * doubling the lines of the present one.
 */
static void dxgrab_double_lines(struct dxgrab *dx, unsigned int field)
{
	for (unsigned int row = 0; row < FIELD_LINES; row++)
		memcpy(dx->cur_frame + (2 * row + !field) * LINE_BYTES,
		       dx->cur_frame + (2 * row + field) * LINE_BYTES,
		       LINE_BYTES);
}

static void end_of_field(struct dxgrab *dx)
{
	struct dxgrab_buf *buf = dx->cur_buf;
	bool interlaced = dx->field_mode != V4L2_FIELD_ALTERNATE;
	bool single = false;
	unsigned int sequence;

	if (!dx->vpkts)
		return;

	dx->last_field = jiffies ?: 1;

	/* the tail of the field is missing */
	missing_video(dx, dx->next_pos, FIELD_LINES * PKTS_PER_LINE);

	dx->bad_fields <<= 1;
	if (dx->field_missing > 4 * PKTS_PER_LINE)
		dx->bad_fields |= 1;
	dx->field_missing = 0;
	dxgrab_update_signal(dx);
	dx->vpkts = 0;
	if (dx->stats_armed)
		dx->stats.all_fields++;
	dx->stats_armed = true;

	if (!atomic_read(&dx->video_stream))
		return;

	if (dx->previous_field == dx->field)
		dev_dbg(&dx->intf->dev, "%s: same field twice (%u)\n",
			__func__, dx->field);
	dx->previous_field = dx->field;

	/*
	 * Count frames even when there is no buffer, so that userspace can see
	 * the drops. Both fields of a frame share the number.
	 *
	 * An interlaced frame is complete after the bottom field. But e.g. at
	 * transitions between recordings, VCRs send fields of a single parity
	 * for a while (or skip one): then complete the frame on a second top
	 * field too, or on a bottom field without a top one. Otherwise, video
	 * stalls until a bottom field happens to come.
	 */
	if (interlaced) {
		if (!dx->field && !dx->top_done) {
			/* the bottom field goes to the same buffer */
			dx->top_done = true;
			return;
		}
		single = !dx->field || !dx->top_done;
		dx->top_done = false;
		sequence = dx->sequence++;
	} else {
		sequence = dx->sequence;
		if (dx->field)
			dx->sequence++;
	}

	if (!buf) {
		dx->stats.no_buf++;
		dev_dbg_ratelimited(&dx->intf->dev,
				    "%s: NO BUF, dropped field\n", __func__);
		return;
	}

	if (interlaced) {
		buf->vb.field = V4L2_FIELD_INTERLACED;
		if (single && dx->filling == buf)
			dxgrab_double_lines(dx, dx->field);
	} else {
		buf->vb.field = dx->field ? V4L2_FIELD_BOTTOM : V4L2_FIELD_TOP;
	}
	buf->vb.sequence = sequence;
	buf->vb.vb2_buf.timestamp = ktime_get_ns();
	vb2_set_plane_payload(&buf->vb.vb2_buf, 0,
			      dxgrab_image_size(dx->field_mode));
	dx->stats.fields++;
	/*
	 * Hiding a few missing packets is fine (the device sometimes drops 13
	 * of them, i.e. less than 2 lines), but not more than 4 lines (e.g.
	 * while the decoder locks after a stream start).
	 */
	if (dx->filling == buf && dx->filling_ok && !single &&
	    dx->filling_missing <= 4 * PKTS_PER_LINE) {
		vb2_buffer_done(&buf->vb.vb2_buf, VB2_BUF_STATE_DONE);
	} else {
		dx->stats.error_bufs++;
		vb2_buffer_done(&buf->vb.vb2_buf, VB2_BUF_STATE_ERROR);
	}
	list_del(&buf->list);
	dx->filling = NULL;
	get_buf_frame(dx);
}

static void demux_one(struct dxgrab *dx,
		      const struct af9035_packet *pkt)
{
	u32 val = be32_to_cpu(pkt->val);
	unsigned to_read = HEADER_SIZE(val);

	switch (HEADER_TYPE(val)) {
	case TYPE_VIDEO:
		put_video(dx, val, pkt->data, to_read);
		break;
	case TYPE_VBI:
		/* the first VBI line after active video ends the field */
		end_of_field(dx);
		break;
	case TYPE_AUDIO:
		if (dx->stats_armed)
			dx->stats.audio_bytes += to_read;
		if (atomic_read(&dx->snd_stream))
			write_audio(dx, pkt->data, to_read);
		break;
	case TYPE_ANC:
		/* 00 ff ff, DID, DBN, DC, 4 user data words, checksum, filler */
		if (!memcmp(pkt->data, "\x00\xff\xff", 3) &&
		    memcmp(dx->anc, &pkt->data[6], sizeof(dx->anc))) {
			memcpy(dx->anc, &pkt->data[6], sizeof(dx->anc));
			dx->anc_changes++;
		}
		break;
	case TYPE_COUNTER:
		break;
	default:
		dev_dbg_ratelimited(&dx->intf->dev,
				    "%s: unknown packet type val=%.8x\n",
				    __func__, val);
		break;
	}
}

static unsigned demux_packet(struct dxgrab *dx,
			     const uint8_t *isoc_data, uint32_t len)
{
	const struct af9035_packet *pkt;
	unsigned to_read, had_in_buf = dx->packet_buf_ptr, garbled = 0;
	uint32_t val;

	/*dev_dbg(&dx->intf->dev, " off=%8zx len=%4u buf_ptr=%3u",
		dx->off, len, dx->packet_buf_ptr);*/

	if (dx->packet_buf_ptr) {
		bool done = true;
		pkt = (void *)dx->packet_buf;

		/* the header itself was split, complete it first */
		if (dx->packet_buf_ptr < sizeof(*pkt)) {
			to_read = min_t(unsigned, len,
					sizeof(*pkt) - dx->packet_buf_ptr);
			copy_to_local(dx, isoc_data, to_read);
			return to_read;
		}

		to_read = HEADER_SIZE(be32_to_cpu(pkt->val));
		if (!header_ok(be32_to_cpu(pkt->val))) {
			if (dx->stats_armed)
				dx->stats.bad_hdr++;
			dev_dbg_ratelimited(&dx->intf->dev,
					    "BAD buffered header val=%.8x\n",
					    be32_to_cpu(pkt->val));
			/* drop it and resync on the current data */
			demux_lost(dx);
			return 0;
		}

		to_read += sizeof(*pkt) - dx->packet_buf_ptr;

		if (len < to_read) {
			done = false;
			to_read = len;
		}

		copy_to_local(dx, isoc_data, to_read);
		if (!done)
			return to_read;

		/*
		 * The packet spans isoc frames. If data were lost in between,
		 * the rest is from elsewhere and no header follows. Drop it.
		 * (Not for counters: their payload may be missing, see below.)
		 *
		 * But seen in a VM: the header of the following packet is
		 * garbled, while the stream is intact otherwise. Then the
		 * packet after that is where expected. Keep this packet and
		 * skip only the garbled one.
		 */
		if (HEADER_TYPE(be32_to_cpu(pkt->val)) != TYPE_COUNTER &&
		    to_read < len && isoc_data[to_read] != 0xfa) {
			unsigned next = to_read + AF_PACKET_SIZE;

			if (next + 4 <= len &&
			    header_is_second_next(be32_to_cpu(pkt->val),
				get_unaligned_be32(&isoc_data[next]))) {
				if (dx->stats_armed)
					dx->stats.garbled++;
				dev_dbg_ratelimited(&dx->intf->dev,
						    "garbled header after val=%.8x skipped, %u so far\n",
						    be32_to_cpu(pkt->val),
						    dx->stats.garbled);
				garbled = AF_PACKET_SIZE;
			} else {
				if (dx->stats_armed)
					dx->stats.spliced++;
				dev_dbg_ratelimited(&dx->intf->dev,
						    "spliced packet val=%.8x dropped\n",
						    be32_to_cpu(pkt->val));
				demux_lost(dx);
				return to_read;
			}
		}

		dx->packet_buf_ptr = 0;
	} else {
		if (dx->resync) {
			unsigned skip = resync_scan(dx, isoc_data, len);

			dx->resync_skipped += skip;
			if (!dx->resync)
				dev_dbg_ratelimited(&dx->intf->dev,
						    "resynced, skipped %u bytes\n",
						    dx->resync_skipped);
			if (skip)
				return skip;
		}

		pkt = (void *)isoc_data;

		if (len < sizeof(*pkt)) {
			copy_to_local(dx, isoc_data, len);
			return len;
		}
	}

	val = be32_to_cpu(pkt->val);
	to_read = HEADER_SIZE(val);
	if (!header_ok(val)) {
		/* data were lost, find the packet boundaries again */
		if (dx->stats_armed)
			dx->stats.bad_hdr++;
		dev_dbg_ratelimited(&dx->intf->dev, "BAD header val=%.8x\n",
				    val);
		demux_lost(dx);
		/* (buffered headers were checked already, so this is fresh) */
		return 0;
	}

	if (len < sizeof(*pkt) + to_read) {
		copy_to_local(dx, isoc_data, len);
		//pr_cont(" STRAY need=%zu\n", sizeof(*pkt) + to_read);
		return len;
	}

	if (to_read) {
		/* counter packet with the payload missing (FW bug) */
		if (HEADER_TYPE(val) == TYPE_COUNTER && to_read == 4 &&
		    header_ok(get_unaligned_be32(pkt->data))) {
			//pr_cont(" BAD -- retrying\n");
			copy_to_local(dx, pkt->data, 4);
		} else
			demux_one(dx, pkt);
	}

	/*pr_cont(" sub=%3u advancing=%3zu\n", had_in_buf,
		sizeof(*pkt) + to_read - had_in_buf);*/

	return sizeof(*pkt) + to_read - had_in_buf + garbled;
}

static bool dxgrab_output_to_frame(struct dxgrab *dx,
				   const u8 *data, unsigned len)
{
	unsigned size;

	while (len) {
		size = demux_packet(dx, data, len);
		data += size;
		len -= size;
	}

	return false;
}

/* =========================== ALSA =========================== */

static const struct snd_pcm_hardware snd_dxgrab_digital_hw = {
	.info = SNDRV_PCM_INFO_BATCH |
		SNDRV_PCM_INFO_MMAP |
		SNDRV_PCM_INFO_INTERLEAVED |
		SNDRV_PCM_INFO_BLOCK_TRANSFER |
		SNDRV_PCM_INFO_MMAP_VALID,
	.formats = SNDRV_PCM_FMTBIT_S16_LE,
	.rates = SNDRV_PCM_RATE_48000,
	.rate_min = 48000,
	.rate_max = 48000,
	.channels_min = 2,
	.channels_max = 2,
	.period_bytes_min = 11059,
	.period_bytes_max = 13516,
	.periods_min = 2,
	.periods_max = 98,
	.buffer_bytes_max = AUDIO_BUFFER,
};

static int snd_dxgrab_pcm_open(struct snd_pcm_substream *substream)
{
	struct dxgrab *chip = snd_pcm_substream_chip(substream);
	struct snd_pcm_runtime *runtime = substream->runtime;

	chip->snd_substream = substream;
	runtime->hw = snd_dxgrab_digital_hw;

	return 0;
}

static int snd_dxgrab_pcm_close(struct snd_pcm_substream *substream)
{
	struct dxgrab *chip = snd_pcm_substream_chip(substream);

	atomic_set(&chip->snd_stream, 0);

	return 0;
}

static int snd_dxgrab_prepare(struct snd_pcm_substream *substream)
{
        struct dxgrab *chip = snd_pcm_substream_chip(substream);

        chip->snd_buffer_pos = 0;
        chip->snd_period_pos = 0;

        return 0;
}

static void snd_dxgrab_trigger(struct work_struct *work)
{
	struct dxgrab *chip = container_of(work, struct dxgrab, snd_trigger);
	bool want = atomic_read(&chip->snd_stream);

	if (!chip->snd || want == chip->snd_running)
		return;

	if (want) {
		if (!dxgrab_start(chip))
			chip->snd_running = true;
	} else {
		dxgrab_stop(chip);
		chip->snd_running = false;
	}
}

static int snd_dxgrab_card_trigger(struct snd_pcm_substream *substream, int cmd)
{
	struct dxgrab *chip = snd_pcm_substream_chip(substream);

	switch (cmd) {
	case SNDRV_PCM_TRIGGER_START:
	case SNDRV_PCM_TRIGGER_RESUME:
	case SNDRV_PCM_TRIGGER_PAUSE_RELEASE:
		atomic_set(&chip->snd_stream, 1);
		break;
	case SNDRV_PCM_TRIGGER_STOP:
	case SNDRV_PCM_TRIGGER_SUSPEND:
	case SNDRV_PCM_TRIGGER_PAUSE_PUSH:
		atomic_set(&chip->snd_stream, 0);
		break;
	default:
		return -EINVAL;
	}

	schedule_work(&chip->snd_trigger);

	return 0;
}

static snd_pcm_uframes_t snd_dxgrab_pointer(struct snd_pcm_substream *substream)
{
	struct dxgrab *chip = snd_pcm_substream_chip(substream);

	return chip->snd_buffer_pos;
}

static const struct snd_pcm_ops snd_dxgrab_pcm_ops = {
	.open = snd_dxgrab_pcm_open,
	.close = snd_dxgrab_pcm_close,
	.prepare = snd_dxgrab_prepare,
	.trigger = snd_dxgrab_card_trigger,
	.pointer = snd_dxgrab_pointer,
};

static void dxgrab_snd_private_free(struct snd_card *card)
{
	struct dxgrab *dx = card->private_data;

	v4l2_device_put(&dx->v4l2_dev);
}

static int snd_dxgrab_volume_info(struct snd_kcontrol *kcontrol,
				  struct snd_ctl_elem_info *uinfo)
{
	uinfo->type = SNDRV_CTL_ELEM_TYPE_INTEGER;
	uinfo->count = 1;
	uinfo->value.integer.min = 0;
	uinfo->value.integer.max = AVF_VOLUME_MAX;

	return 0;
}

static int snd_dxgrab_volume_get(struct snd_kcontrol *kcontrol,
				 struct snd_ctl_elem_value *uval)
{
	struct dxgrab *dx = snd_kcontrol_chip(kcontrol);

	uval->value.integer.value[0] = READ_ONCE(dx->volume);

	return 0;
}

static int snd_dxgrab_volume_put(struct snd_kcontrol *kcontrol,
				 struct snd_ctl_elem_value *uval)
{
	struct dxgrab *dx = snd_kcontrol_chip(kcontrol);
	long val = uval->value.integer.value[0];
	int ret = 0, changed;

	if (val < 0 || val > AVF_VOLUME_MAX)
		return -EINVAL;

	mutex_lock(&dx->start_lock);
	changed = dx->volume != val;
	dx->volume = val;
	/* otherwise applied on stream start */
	if (changed && dx->running && dx->intf)
		ret = dxgrab_apply_volume(dx);
	mutex_unlock(&dx->start_lock);

	return ret ?: changed;
}

/* linear gain: 0 = mute, 0x4000 = 0 dB, 0x8000 = +6.02 dB */
static const DECLARE_TLV_DB_LINEAR(snd_dxgrab_volume_tlv, TLV_DB_GAIN_MUTE,
				   602);

static const struct snd_kcontrol_new snd_dxgrab_volume = {
	.iface = SNDRV_CTL_ELEM_IFACE_MIXER,
	.name = "Capture Volume",
	.access = SNDRV_CTL_ELEM_ACCESS_READWRITE |
		  SNDRV_CTL_ELEM_ACCESS_TLV_READ,
	.info = snd_dxgrab_volume_info,
	.get = snd_dxgrab_volume_get,
	.put = snd_dxgrab_volume_put,
	.tlv.p = snd_dxgrab_volume_tlv,
};

static int snd_dxgrab_switch_get(struct snd_kcontrol *kcontrol,
				 struct snd_ctl_elem_value *uval)
{
	struct dxgrab *dx = snd_kcontrol_chip(kcontrol);

	uval->value.integer.value[0] = READ_ONCE(dx->audio_on);

	return 0;
}

static int snd_dxgrab_switch_put(struct snd_kcontrol *kcontrol,
				 struct snd_ctl_elem_value *uval)
{
	struct dxgrab *dx = snd_kcontrol_chip(kcontrol);
	bool on = uval->value.integer.value[0];
	int ret = 0, changed;

	mutex_lock(&dx->start_lock);
	changed = dx->audio_on != on;
	dx->audio_on = on;
	/* otherwise applied on stream start */
	if (changed && dx->running && dx->intf)
		ret = dxgrab_apply_volume(dx);
	mutex_unlock(&dx->start_lock);

	return ret ?: changed;
}

static const struct snd_kcontrol_new snd_dxgrab_switch = {
	.iface = SNDRV_CTL_ELEM_IFACE_MIXER,
	.name = "Capture Switch",
	.info = snd_ctl_boolean_mono_info,
	.get = snd_dxgrab_switch_get,
	.put = snd_dxgrab_switch_put,
};

static int dxgrab_audio_init(struct dxgrab *dx)
{
	struct usb_device *udev = interface_to_usbdev(dx->intf);
	struct snd_card *card;
	struct snd_pcm *pcm;
	int ret;

	INIT_WORK(&dx->snd_trigger, snd_dxgrab_trigger);
	atomic_set(&dx->snd_stream, 0);

        ret = snd_card_new(&dx->intf->dev, SNDRV_DEFAULT_IDX1, KBUILD_MODNAME,
			   THIS_MODULE, 0, &card);
        if (ret < 0)
                return ret;

	/* the card can outlive the video device, so hold a reference */
	v4l2_device_get(&dx->v4l2_dev);
	card->private_data = dx;
	card->private_free = dxgrab_snd_private_free;

	strscpy(card->driver, KBUILD_MODNAME, sizeof(card->driver));
	strscpy(card->shortname, "Dexatek USB grabber", sizeof(card->shortname));
	snprintf(card->longname, sizeof(card->longname),
		 "Dexatek USB video grabber at bus %d device %d", udev->bus->busnum,
		 udev->devnum);

	snd_card_set_dev(card, &dx->intf->dev);

	dx->snd = card;

	ret = snd_pcm_new(card, "dxgrab audio", 0, 0, 1, &pcm);
	if (ret < 0)
		goto err;

	strscpy(pcm->name, "Dexatek USB grabber audio", sizeof(pcm->name));
	pcm->info_flags = 0;
	pcm->private_data = dx;

	snd_pcm_set_ops(pcm, SNDRV_PCM_STREAM_CAPTURE, &snd_dxgrab_pcm_ops);
	ret = snd_ctl_add(card, snd_ctl_new1(&snd_dxgrab_volume, dx));
	if (!ret)
		ret = snd_ctl_add(card, snd_ctl_new1(&snd_dxgrab_switch, dx));
	if (ret < 0)
		goto err;

	/* the data are copied in write_audio(), no need for contiguous memory */
	snd_pcm_set_managed_buffer_all(pcm, SNDRV_DMA_TYPE_VMALLOC,
				       NULL, AUDIO_BUFFER, AUDIO_BUFFER);

	ret = snd_card_register(card);
	if (ret)
		goto err;

	return 0;

err:
	dx->snd = NULL;
	snd_card_free(card);

	return ret;
}

static void dxgrab_audio_free(struct dxgrab *dx)
{
	struct snd_card *card = dx->snd;

	if (!card)
		return;

	/* stops running streams, so no new trigger works can be queued */
	snd_card_disconnect(card);
	flush_work(&dx->snd_trigger);

	if (dx->snd_running) {
		dxgrab_stop(dx);
		dx->snd_running = false;
	}

	dx->snd = NULL;
	snd_card_free_when_closed(card);
}

/* =========================== DEV =========================== */

static int dxgrab_start(struct dxgrab *dx)
{
	int ret;

	mutex_lock(&dx->start_lock);
	if (dx->running++) {
		mutex_unlock(&dx->start_lock);
		return 0;
	}

	dev_dbg(&dx->intf->dev, "%s\n", __func__);

	dx->packet_buf_ptr = 0;
	/* the stream may start in the middle of a packet */
	dx->resync = true;
	dx->resync_skipped = 0;
	dx->stats_armed = false;
	memset(&dx->stats, 0, sizeof(dx->stats));
	memset(dx->anc, 0, sizeof(dx->anc));
	dx->anc_changes = 0;
	dx->last_field = 0;
	dx->field_missing = 0;
	dx->bad_fields = 0;
	dx->signal = true;
	dx->sequence = 0;
	dx->vpkts = 0;
	dx->filling = NULL;
	dx->top_done = false;

	if (dx->intf == NULL) {
		ret = -ENODEV;
		goto err;
	}

	/* the vendor driver reads the decoder ID after the first entry */
	ret = af9035_write_blob(dx, dxgrab_start_decoder, 1);
	if (!ret) {
		u16 id;

		ret = avf_read(dx, AVF_REG_ID, &id);
		if (!ret && id != AVF_ID)
			dev_warn(&dx->intf->dev,
				 "unexpected video decoder ID %.4x\n", id);
	}
	if (!ret)
		ret = af9035_write_blob(dx, dxgrab_start_decoder + 1,
					ARRAY_SIZE(dxgrab_start_decoder) - 1);
	if (!ret)
		ret = avf_load_code(dx);
	if (!ret)
		ret = af9035_write_blob(dx, dxgrab_start_decoder_cont,
					ARRAY_SIZE(dxgrab_start_decoder_cont));
	if (!ret)
		ret = af9035_write_blob(dx, dxgrab_start_frame,
					ARRAY_SIZE(dxgrab_start_frame));
	if (ret) {
		dev_err(&dx->intf->dev, "%s: 1st blob failed\n", __func__);
		goto err;
	}

	ret = dxgrab_submit_urbs(dx);
	if (ret) {
		dev_err(&dx->intf->dev, "%s: submit urbs failed\n",
			__func__);
		goto err;
	}

	ret = af9035_write_blob(dx, dxgrab_start_decoder2,
				ARRAY_SIZE(dxgrab_start_decoder2));
	if (!ret)
		ret = af9035_write_blob(dx, dxgrab_start_stream,
					ARRAY_SIZE(dxgrab_start_stream));
	if (!ret)
		ret = dxgrab_apply_picture(dx);
	if (!ret)
		ret = dxgrab_apply_volume(dx);
	if (ret) {
		dev_err(&dx->intf->dev, "%s: 2nd blob failed\n", __func__);
		goto err_urbs;
	}

	mutex_unlock(&dx->start_lock);

	return 0;
err_urbs:
	dxgrab_kill_urbs(dx);
err:
	dx->running--;
	mutex_unlock(&dx->start_lock);
	return ret;
}

static void dxgrab_print_stats(struct dxgrab *dx)
{
	typeof(dx->stats) *st = &dx->stats;

	dev_dbg(&dx->intf->dev,
		 "buffers: %u done, %u with errors, %u fields without a buffer\n",
		 st->fields, st->error_bufs, st->no_buf);
	dev_dbg(&dx->intf->dev,
		 "stream: %u missing video packets, %u lost isoc frames, %u resyncs, %u spliced, %u garbled, %u bad headers, %u bad video packets\n",
		 st->missing, st->lost_frames, st->resyncs, st->spliced,
		 st->garbled, st->bad_hdr, st->bad_video);
}

static void dxgrab_stop(struct dxgrab *dx)
{
	mutex_lock(&dx->start_lock);
	if (WARN_ON_ONCE(!dx->running))
		goto unlock;

	if (!--dx->running && dx->intf) {
		dev_dbg(&dx->intf->dev, "%s\n", __func__);
		af9035_write_blob(dx, dxgrab_stop_stream,
				  ARRAY_SIZE(dxgrab_stop_stream));
		af9035_sleep(dx);
		dxgrab_kill_urbs(dx);
		dxgrab_print_stats(dx);
	}
unlock:
	mutex_unlock(&dx->start_lock);
}

static void get_buf_frame(struct dxgrab *dx)
{
	if (list_empty(&dx->bufs)) {
		dx->cur_buf = dx->cur_frame = NULL;
		return;
	}

	dx->cur_buf = list_first_entry(&dx->bufs, struct dxgrab_buf,
					   list);
	dx->cur_frame = vb2_plane_vaddr(&dx->cur_buf->vb.vb2_buf, 0);
}

static void dxgrab_complete(struct dxgrab *dx, const u8 *data, unsigned len)
{
	unsigned long flags;

	//print_hex_dump_bytes("pkt: ", DUMP_PREFIX_NONE, data, min(len, 16U));

        spin_lock_irqsave(&dx->buflock, flags);

	if (atomic_read(&dx->video_stream))
		get_buf_frame(dx);
	else
		dx->cur_buf = dx->cur_frame = NULL;

	dxgrab_output_to_frame(dx, data, len);

        spin_unlock_irqrestore(&dx->buflock, flags);
}

static void dxgrab_lost(struct dxgrab *dx, int status)
{
	unsigned long flags;

	spin_lock_irqsave(&dx->buflock, flags);
	demux_lost(dx);
	/* before the stream really starts, all frames fail */
	if (dx->stats_armed) {
		dx->stats.lost_frames++;
		dev_dbg_ratelimited(&dx->intf->dev,
				    "lost isoc frame (status %d), %u so far\n",
				    status, dx->stats.lost_frames);
	}
	spin_unlock_irqrestore(&dx->buflock, flags);
}

static void dxgrab_urb_complete(struct urb *urb)
{
        struct dxgrab *dx = urb->context;
	int ret;
	u8 *b;

/*	dev_dbg(&dx->intf->dev, "%s: %s urb (%p) completion status=%d length=%d/%d pack_num=%d errors=%d\n",
		__func__,
		usb_pipetype(urb->pipe) == PIPE_ISOCHRONOUS ? "isoc" : "bulk",
		urb, urb->status, urb->actual_length,
		urb->transfer_buffer_length, urb->number_of_packets,
		urb->error_count);*/

	switch (urb->status) {
	case 0:			/* success */
	case -ETIMEDOUT:	/* NAK */
		break;
	case -ECONNRESET:	/* kill */
	case -ENOENT:
	case -ESHUTDOWN:
		return;
	default:        /* error */
		dev_dbg_ratelimited(&dx->intf->dev,
				    "%s: urb completion failed=%d\n",
				    __func__, urb->status);
		break;
	}

	b = (u8 *)urb->transfer_buffer;
	switch (usb_pipetype(urb->pipe)) {
	case PIPE_ISOCHRONOUS:
		for (unsigned i = 0; i < urb->number_of_packets; i++) {
			/*dev_dbg(&dx->intf->dev,
				"%s: iso frame descriptor %u state=%d len=%d\n",
				__func__,
				i, urb->iso_frame_desc[i].status,
				urb->iso_frame_desc[i].actual_length);*/
			if (urb->iso_frame_desc[i].status != 0)
				dxgrab_lost(dx,
					    urb->iso_frame_desc[i].status);
			else if (urb->iso_frame_desc[i].actual_length > 0)
				dxgrab_complete(dx,
						b + urb->iso_frame_desc[i].offset,
						urb->iso_frame_desc[i].actual_length);

			urb->iso_frame_desc[i].status = 0;
			urb->iso_frame_desc[i].actual_length = 0;
		}
		break;
	default:
		dev_err(&dx->intf->dev,
			"unknown endpoint type in completion handler\n");
		return;
	}

	ret = usb_submit_urb(urb, GFP_ATOMIC);
	if (ret)
		dev_dbg(&dx->intf->dev, "%s: usb_submit_urb() failed=%d\n",
			__func__, ret);
}

static int af9035_load_fw(struct dxgrab *dx)
{
	const struct firmware *fw;
	int ret;

	ret = request_firmware(&fw, DXGRAB_FIRMWARE, &dx->intf->dev);
	if (ret < 0) {
		dev_err(&dx->intf->dev, "fw request for %s failed\n",
			DXGRAB_FIRMWARE);
		return ret;
	}

	ret = af9035_download_firmware(dx, fw);
	release_firmware(fw);
	if (ret < 0)
		dev_err(&dx->intf->dev, "fw upload failed\n");

	return ret;
}

static void dxgrab_stream_free(struct dxgrab *dx)
{
	for (unsigned a = 0; a < ARRAY_SIZE(dx->stream_bufs); a++) {
		kfree(dx->stream_bufs[a]);
		dx->stream_bufs[a] = NULL;
		usb_free_urb(dx->urbs[a]);
		dx->urbs[a] = NULL;
	}
}

static int dxgrab_stream_init(struct dxgrab *dx)
{
	/* 15 * 32 * 3072 */
	struct usb_device *udev = interface_to_usbdev(dx->intf);
	struct urb *urb;

	for (unsigned i = 0; i < ARRAY_SIZE(dx->stream_bufs); i++) {
		dx->stream_bufs[i] = kcalloc(STREAM_BUFS_PER_URB,
						 STREAM_BUF_SIZE, GFP_KERNEL);
		if (!dx->stream_bufs[i])
			goto err;

		dx->urbs[i] = urb = usb_alloc_urb(STREAM_BUFS_PER_URB,
						      GFP_KERNEL);
		if (!urb)
			goto err;

		urb->dev = udev;
		urb->context = dx;
		urb->complete = dxgrab_urb_complete;
		urb->pipe = usb_rcvisocpipe(udev, EP_NUM(EP_STREAM_IN));
		urb->transfer_flags = URB_ISO_ASAP;
		urb->interval = 1;
		urb->number_of_packets = STREAM_BUFS_PER_URB;
		urb->transfer_buffer_length = STREAM_BUFS_PER_URB *
			STREAM_BUF_SIZE;
		urb->transfer_buffer = dx->stream_bufs[i];

		for (unsigned j = 0; j < STREAM_BUFS_PER_URB; j++) {
			urb->iso_frame_desc[j].offset = STREAM_BUF_SIZE * j;
			urb->iso_frame_desc[j].length = STREAM_BUF_SIZE;
		}
	}

	return 0;
err:
	dxgrab_stream_free(dx);
	return -ENOMEM;
}

static int af9035_sleep(struct dxgrab *dx)
{
	unsigned counter = 20;
	int ret;
	u8 tmp;

	ret = af9035_wr_reg(dx, REG_OFDM_SUSPEND, 0x01);
	if (ret)
		return ret;
	ret = af9035_wr_reg(dx, REG_OFDM_TRIGGER, 0x00);
	if (ret)
		return ret;

	do {
		ret = af9035_rd_reg(dx, REG_OFDM_SUSPEND, &tmp);
		if (ret)
			return ret;
		if (tmp == 0)
			break;
		msleep(5);
	} while (counter-- > 0);

	ret = af9035_rd_reg(dx, REG_OFDM_POWER, &tmp);
	if (ret)
		return ret;
	tmp |= REG_OFDM_POWER_DOWN;
	ret = af9035_wr_reg(dx, REG_OFDM_POWER, tmp);
	if (ret)
		return ret;

	return 0;
}

static int dxgrab_dev_init(struct dxgrab *dx)
{
	int ret;

	ret = af9035_identify_state(dx);
	if (ret < 0)
		goto err;

	dev_dbg(&dx->intf->dev, "%s: state=%s\n", __func__,
		 ret == COLD ? "COLD" : "WARM");

	if (ret == COLD) {
		ret = af9035_load_fw(dx);
		if (ret < 0)
			goto err;
	}

	ret = dxgrab_stream_init(dx);
	if (ret < 0)
		goto err;

	/* the demodulator is not used, keep it asleep */
	ret = af9035_sleep(dx);
	if (ret < 0)
		goto err_stream;

	return 0;
err_stream:
	dxgrab_stream_free(dx);
err:
	return ret;
}

static void dxgrab_dev_exit(struct dxgrab *dx)
{
	dxgrab_stream_free(dx);
}

/*
 * debugfs file avf_reg: write "reg" to select a decoder register, or
 * "reg val" to also write it; read to get the selected register's value.
 * Numbers are hexadecimal.
 */
static ssize_t dxgrab_dbg_reg_read(struct file *file, char __user *ubuf,
				   size_t count, loff_t *ppos)
{
	struct dxgrab *dx = file->private_data;
	char buf[32];
	u16 val;
	int ret, len;

	if (*ppos)
		return 0;

	mutex_lock(&dx->start_lock);
	ret = dx->intf ? avf_read(dx, dx->dbg_reg, &val) :
		-ENODEV;
	mutex_unlock(&dx->start_lock);
	if (ret)
		return ret;

	len = scnprintf(buf, sizeof(buf), "%04x: %04x\n", dx->dbg_reg, val);

	return simple_read_from_buffer(ubuf, count, ppos, buf, len);
}

static ssize_t dxgrab_dbg_reg_write(struct file *file, const char __user *ubuf,
				    size_t count, loff_t *ppos)
{
	struct dxgrab *dx = file->private_data;
	char buf[32];
	unsigned int reg, val;
	int n, ret = 0;

	if (count >= sizeof(buf))
		return -EINVAL;
	if (copy_from_user(buf, ubuf, count))
		return -EFAULT;
	buf[count] = 0;

	n = sscanf(buf, "%x %x", &reg, &val);
	if (n < 1 || reg > 0xffff || (n == 2 && val > 0xffff))
		return -EINVAL;

	mutex_lock(&dx->start_lock);
	dx->dbg_reg = reg;
	if (n == 2)
		ret = dx->intf ? avf_write(dx, reg, val) : -ENODEV;
	mutex_unlock(&dx->start_lock);

	return ret ?: count;
}

static const struct file_operations dxgrab_dbg_reg_fops = {
	.owner = THIS_MODULE,
	.open = simple_open,
	.read = dxgrab_dbg_reg_read,
	.write = dxgrab_dbg_reg_write,
	.llseek = default_llseek,
};

static void dxgrab_debugfs_init(struct dxgrab *dx)
{
	char name[64];

	snprintf(name, sizeof(name), KBUILD_MODNAME "-%s", dev_name(&dx->intf->dev));
	dx->debugfs = debugfs_create_dir(name, NULL);
	debugfs_create_file("avf_reg", 0600, dx->debugfs, dx,
			    &dxgrab_dbg_reg_fops);
}

static int dxgrab_check_endpoints(struct usb_interface *intf)
{
	static const u8 bulk_eps[] = { EP_CMD_OUT, EP_CMD_IN, 0 };
	const struct usb_host_interface *alt = intf->cur_altsetting;

	if (!usb_check_bulk_endpoints(intf, bulk_eps))
		return -ENODEV;

	for (unsigned i = 0; i < alt->desc.bNumEndpoints; i++) {
		const struct usb_endpoint_descriptor *ep = &alt->endpoint[i].desc;

		if (ep->bEndpointAddress != EP_STREAM_IN)
			continue;

		if (!usb_endpoint_xfer_isoc(ep) ||
		    usb_endpoint_maxp(ep) * usb_endpoint_maxp_mult(ep) >
		    STREAM_BUF_SIZE)
			return -ENODEV;

		return 0;
	}

	return -ENODEV;
}

static int dxgrab_probe(struct usb_interface *intf,
			const struct usb_device_id *id)
{
	struct dxgrab *dx;
	int ret;

	dev_dbg(&intf->dev, "%s: altset=%u\n", __func__,
		 intf->cur_altsetting->desc.bAlternateSetting);

	if (intf->cur_altsetting->desc.bAlternateSetting != 1) {
		/*
		 * The device cannot go back from altsetting 0 to 1 once it was
		 * in 1 (e.g. after rmmod, the core switches to 0 on unbind):
		 * the first command is then never answered. Like the vendor
		 * driver, reset the device, so that it is in the same state as
		 * after plugging it in, where the switch works.
		 */
		dev_dbg(&intf->dev, "resetting the device\n");
		ret = usb_reset_device(interface_to_usbdev(intf));
		if (ret) {
			dev_err(&intf->dev, "%s: reset failed: %d\n", __func__,
				ret);
			return ret;
		}

		dev_dbg(&intf->dev, "switching to altset 1\n");
		ret = usb_set_interface(interface_to_usbdev(intf),
				intf->cur_altsetting->desc.bInterfaceNumber, 1);
		if (ret) {
			dev_err(&intf->dev, "%s: cannot set altset to 1\n", __func__);
			return ret;
		}

		dev_dbg(&intf->dev, "%s: altset=%u\n", __func__,
			 intf->cur_altsetting->desc.bAlternateSetting);
	}

	ret = dxgrab_check_endpoints(intf);
	if (ret) {
		dev_err(&intf->dev, "unexpected endpoints\n");
		return ret;
	}

	dx = kzalloc(sizeof(*dx), GFP_KERNEL);
	if (!dx)
		return -ENOMEM;

	mutex_init(&dx->vb2q_lock);
	mutex_init(&dx->v4l2_lock);
	mutex_init(&dx->usb_lock);
	mutex_init(&dx->start_lock);
	spin_lock_init(&dx->buflock);
	INIT_LIST_HEAD(&dx->bufs);

	dx->intf = usb_get_intf(intf);

	ret = dxgrab_dev_init(dx);
	if (ret)
		goto err_free;

	ret = dxgrab_video_init(dx);
	if (ret)
		goto err_dev;

	v4l2_device_get(&dx->v4l2_dev);

	ret = dxgrab_audio_init(dx);
	if (ret)
		goto err_video;

	usb_set_intfdata(intf, dx);
	dxgrab_debugfs_init(dx);

	return 0;
err_video:
	dxgrab_video_free(dx);
	dxgrab_dev_exit(dx);
	usb_put_intf(dx->intf);
	dx->intf = NULL;
	/* v4l2_dev is registered, dxgrab_release() frees dx */
	v4l2_device_put(&dx->v4l2_dev);
	return ret;
err_dev:
	dxgrab_dev_exit(dx);
err_free:
	usb_put_intf(dx->intf);
	kfree(dx);
	return ret;
}

static void dxgrab_disconnect(struct usb_interface *intf)
{
	struct dxgrab *dx = usb_get_intfdata(intf);

	usb_set_intfdata(intf, NULL);

	dev_dbg(&intf->dev, "%s: %zu\n", __func__, intf->cur_altsetting - intf->altsetting);

	debugfs_remove_recursive(dx->debugfs);
	dxgrab_audio_free(dx);
	dxgrab_video_free(dx);

	/*
	 * Kill URBs unconditionally: their buffers are freed below. Clear intf
	 * under start_lock so that a racing dxgrab_start() sees it.
	 */
	mutex_lock(&dx->start_lock);
	dxgrab_kill_urbs(dx);
	usb_put_intf(dx->intf);
	dx->intf = NULL;
	mutex_unlock(&dx->start_lock);

	dxgrab_dev_exit(dx);
	v4l2_device_put(&dx->v4l2_dev);
}

static const struct usb_device_id dxgrab_usb_ids[] = {
	{ USB_DEVICE(USB_VID_DEXATEK, 0x6105) },
	{}
};
MODULE_DEVICE_TABLE(usb, dxgrab_usb_ids);

static struct usb_driver dxgrab_usb_driver = {
	.name           = KBUILD_MODNAME,
	.probe          = dxgrab_probe,
	.disconnect     = dxgrab_disconnect,
	.id_table       = dxgrab_usb_ids
};

module_usb_driver(dxgrab_usb_driver);
MODULE_DESCRIPTION("Dexatek USB video grabber (AF9035 + AVF 4910B) driver");
MODULE_LICENSE("GPL");
MODULE_FIRMWARE(DXGRAB_FIRMWARE);
