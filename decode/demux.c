#include <assert.h>
#include <err.h>
#include <errno.h>
#include <fcntl.h>
#include <stdbool.h>
#include <stdio.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>

#include <arpa/inet.h>

#include "common.h"

#define pr_cont(...)			do {		\
	if (verbosity >= 2)				\
		printf(__VA_ARGS__);			\
} while (0)
#define dev_dbg(dev, ...)		pr_cont(__VA_ARGS__)
#define dump_data_limitedX(P, B, C, L)	do {		\
	if (verbosity >= 2)				\
		dump_data_limited(P, B, C, L);		\
} while (0)

#define be32_to_cpu(x)		ntohl(x)
#define WARN_ON(x)		do { fflush(stdout); assert(!(x)); } while (0)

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
		uint8_t FA;
		uint32_t val;
	};
	uint8_t data[];
} __attribute__((packed));

#define HEADER_FA(val)		(((val) >> 24) & 0xff)
#define HEADER_PKT_IDX(val)	(((val) >> 17) & 0x7)
#define HEADER_FIELD(val)	(((val) >> 10) & 0x1)
#define HEADER_TYPE(val)	(((val) >>  4) & 0xf)

static inline unsigned HEADER_SIZE(const uint32_t val)
{
	return (((val >> 8) & 0x3) << 6) | (((val >> 20) & 0xf) << 2);
}

static inline unsigned HEADER_LINE(const uint32_t val)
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

/* active video is on lines 23-310 in field 0 and 24-311 in field 1 */
static inline unsigned first_active_line(unsigned field)
{
	return 23 + field;
}

static const char type_char[16] = {
	[TYPE_COUNTER] = 'C',
	[TYPE_VIDEO] = 'V',
	[TYPE_AUDIO] = 'A',
	[TYPE_VBI] = 'S',
	[TYPE_ANC] = 'U',
};

static void copy_to_local(struct af9035 *af9035, const uint8_t *isoc_data,
			  unsigned to_copy)
{
	memmove(af9035->packet_buf + af9035->packet_buf_ptr, isoc_data,
		to_copy);
	af9035->packet_buf_ptr += to_copy;
}

static void put_video(struct af9035 *af9035, uint32_t val,
		      const uint8_t *data, unsigned size)
{
	unsigned row = HEADER_LINE(val) - first_active_line(HEADER_FIELD(val));
	unsigned idx = HEADER_PKT_IDX(val);

	if (size != VIDEO_PKT_SIZE || row >= FIELD_LINES ||
	    idx >= PKTS_PER_LINE) {
		pr_cont(" BAD video pkt (%.8x)", val);
		return;
	}

	af9035->vpkts++;
	if (af9035->synced && video_fd >= 0)
		memcpy(&af9035->videobuf[row * LINE_BYTES +
					 idx * VIDEO_PKT_SIZE], data, size);
}

static void end_of_field(struct af9035 *af9035)
{
	if (!af9035->vpkts)
		return;

	pr_cont("\n");
	dev_dbg(&af9035->intf->dev, " ");
	if (af9035->synced && video_fd >= 0) {
		pr_cont("dumping; ");
		write(video_fd, af9035->videobuf, sizeof(af9035->videobuf));
		memset(af9035->videobuf, 0, sizeof(af9035->videobuf));
	}
	pr_cont("vpkts=%u\n", af9035->vpkts);
	af9035->vpkts = 0;
}

static void demux_one(struct af9035 *af9035,
			  const struct af9035_packet *pkt)
{
	uint32_t val = be32_to_cpu(pkt->val);
	unsigned to_read = HEADER_SIZE(val);

	switch (HEADER_TYPE(val)) {
	case TYPE_VIDEO:
		put_video(af9035, val, pkt->data, to_read);
		break;
	case TYPE_VBI:
		/* the first VBI line after active video ends the field */
		end_of_field(af9035);
		if (!af9035->synced) {
			af9035->vpkts = 0;
			af9035->synced = true;
		}
		break;
	case TYPE_AUDIO:
		if (af9035->synced && audio_fd >= 0)
			write(audio_fd, pkt->data, to_read);
		break;
	case TYPE_ANC:
	case TYPE_COUNTER:
		break;
	default:
		pr_cont(" UNKNOWN type");
		break;
	}

	dump_data_limitedX("payl", pkt->data, to_read, 12);
}

static unsigned demux_packet(struct af9035 *af9035, const uint8_t *isoc_data,
			     uint32_t len)
{
	const struct af9035_packet *pkt;
	unsigned to_read, had_in_buf = af9035->packet_buf_ptr;
	uint32_t val;

	dev_dbg(&af9035->intf->dev, " off=%8zx len=%4u buf_ptr=%3u",
		af9035->off, len, af9035->packet_buf_ptr);

	if (af9035->packet_buf_ptr) {
		bool done = true;
		pkt = (void *)af9035->packet_buf;

		/* the header itself was split, complete it first */
		if (af9035->packet_buf_ptr < sizeof(*pkt)) {
			to_read = min(len,
				      sizeof(*pkt) - af9035->packet_buf_ptr);
			copy_to_local(af9035, isoc_data, to_read);
			return to_read;
		}

		to_read = HEADER_SIZE(be32_to_cpu(pkt->val));
		if (pkt->FA != 0xfa || to_read > PACKET_SIZE - sizeof(*pkt)) {
			pr_cont(" BAD buf_ptr sz=%u val=%.8x\n",
				to_read, be32_to_cpu(pkt->val));
			/* drop it and parse the current data from scratch */
			af9035->packet_buf_ptr = 0;
			return 0;
		}

		to_read += sizeof(*pkt) - af9035->packet_buf_ptr;

		if (len < to_read) {
			done = false;
			to_read = len;
		}

		copy_to_local(af9035, isoc_data, to_read);
		if (!done)
			return to_read;

		af9035->packet_buf_ptr = 0;
	} else {
		pkt = (void *)isoc_data;

		if (len < sizeof(*pkt)) {
			copy_to_local(af9035, isoc_data, len);
			return len;
		}
	}

	if (pkt->FA != 0xfa) {
		pr_cont(" BAD(%.8x)\n", be32_to_cpu(pkt->val));
		return 4;
	}

	val = be32_to_cpu(pkt->val);
	to_read = HEADER_SIZE(val);
	if (to_read > PACKET_SIZE - sizeof(*pkt)) {
		pr_cont(" BAD size(%.8x)\n", val);
		return 4;
	}
	pr_cont(" hdr=%.8x %c F=%u line=%3u idx=%u len=%3u",
		val, type_char[HEADER_TYPE(val)] ?: '?', HEADER_FIELD(val),
		HEADER_LINE(val), HEADER_PKT_IDX(val), to_read);

	if (len < sizeof(*pkt) + to_read) {
		copy_to_local(af9035, isoc_data, len);
		pr_cont(" STRAY need=%zu\n", sizeof(*pkt) + to_read);
		return len;
	}

	if (to_read) {
		/* counter packet with the payload missing (FW bug) */
		if (HEADER_TYPE(val) == TYPE_COUNTER && to_read == 4 &&
		    pkt->data[0] == 0xfa) {
			pr_cont(" BAD -- retrying\n");
			copy_to_local(af9035, pkt->data, 4);
		} else
			demux_one(af9035, pkt);
	}

	pr_cont(" sub=%3u advancing=%3zu\n", had_in_buf,
		sizeof(*pkt) + to_read - had_in_buf);

	return sizeof(*pkt) + to_read - had_in_buf;
}

void demux(struct af9035 *af9035, const uint8_t *isoc_data, uint32_t len)
{
	unsigned size;

	while (len) {
		size = demux_packet(af9035, isoc_data, len);
		af9035->off += size;
		isoc_data += size;
		len -= size;
	}
}
