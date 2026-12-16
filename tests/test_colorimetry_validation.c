// SPDX-License-Identifier: GPL-2.0-or-later
/* Run on an idle loopback output with keep_format disabled. */

#include <err.h>
#include <errno.h>
#include <fcntl.h>
#include <linux/videodev2.h>
#include <string.h>
#include <sys/ioctl.h>
#include <unistd.h>

static void check_format(const char *op, const struct v4l2_pix_format *got,
			 const struct v4l2_pix_format *want)
{
	if (got->width != want->width || got->height != want->height ||
	    got->pixelformat != want->pixelformat)
		errx(1,
		     "%s: unexpected layout, check keep_format and other users",
		     op);
	if (got->colorspace != want->colorspace ||
	    got->ycbcr_enc != want->ycbcr_enc ||
	    got->quantization != want->quantization)
		errx(1,
		     "%s: got colorspace/encoding/range %u/%u/%u, expected %u/%u/%u",
		     op, got->colorspace, got->ycbcr_enc, got->quantization,
		     want->colorspace, want->ycbcr_enc, want->quantization);
#ifdef V4L2_MAP_XFER_FUNC_DEFAULT
	if (got->xfer_func != want->xfer_func)
		errx(1, "%s: got transfer function %u, expected %u", op,
		     got->xfer_func, want->xfer_func);
#endif
}

static void test_format(int fd, const struct v4l2_pix_format *request,
			const struct v4l2_pix_format *want)
{
	struct v4l2_format fmt = { .type = V4L2_BUF_TYPE_VIDEO_OUTPUT };
	struct v4l2_format readback = { .type = V4L2_BUF_TYPE_VIDEO_OUTPUT };

	fmt.fmt.pix = *request;
	if (ioctl(fd, VIDIOC_TRY_FMT, &fmt) < 0)
		err(1, "VIDIOC_TRY_FMT");
	check_format("TRY_FMT", &fmt.fmt.pix, want);

	/* Give S_FMT the original request, even if TRY_FMT corrected it. */
	fmt.fmt.pix = *request;
	if (ioctl(fd, VIDIOC_S_FMT, &fmt) < 0)
		err(1, "VIDIOC_S_FMT");
	check_format("S_FMT", &fmt.fmt.pix, want);
	if (ioctl(fd, VIDIOC_G_FMT, &readback) < 0)
		err(1, "VIDIOC_G_FMT");
	check_format("G_FMT", &readback.fmt.pix, want);
}

#ifdef V4L2_PIX_FMT_HSV24
static void test_hsv(int fd, struct v4l2_pix_format pix, unsigned int fourcc)
{
	struct v4l2_format probe = { .type = V4L2_BUF_TYPE_VIDEO_OUTPUT };
	struct v4l2_pix_format invalid;

	/* Older kernels may lack support for this pixel format. */
	pix.pixelformat = fourcc;
	pix.hsv_enc = V4L2_HSV_ENC_180;
	probe.fmt.pix = pix;
	if (ioctl(fd, VIDIOC_TRY_FMT, &probe) < 0) {
		if (errno != EINVAL)
			err(1, "VIDIOC_TRY_FMT");
		warnx("Skipping unsupported HSV format %#x", fourcc);
		return;
	}

	test_format(fd, &pix, &pix);
	pix.width = 320;
	pix.hsv_enc = V4L2_HSV_ENC_256;
	test_format(fd, &pix, &pix);

	pix.width = 640;
	pix.hsv_enc = V4L2_YCBCR_ENC_DEFAULT;
	invalid = pix;
	invalid.hsv_enc = V4L2_HSV_ENC_180 | 0x100;
	test_format(fd, &invalid, &pix);
	pix.width = 320;
	invalid = pix;
	invalid.ycbcr_enc = V4L2_YCBCR_ENC_601;
	test_format(fd, &invalid, &pix);
}
#endif

int main(int argc, char **argv)
{
	struct v4l2_capability cap = { 0 };
	struct v4l2_format current = { .type = V4L2_BUF_TYPE_VIDEO_OUTPUT };
	struct v4l2_pix_format pix = {
		.height = 480,
		.pixelformat = V4L2_PIX_FMT_YUYV,
		.priv = V4L2_PIX_FMT_PRIV_MAGIC,
		.colorspace = V4L2_COLORSPACE_REC709,
	};
	struct v4l2_pix_format invalid;
	int fd;

	if (argc != 2)
		errx(1, "Usage: %s /dev/videoN", argv[0]);
	fd = open(argv[1], O_RDWR);
	if (fd < 0)
		err(1, "%s", argv[1]);
	if (ioctl(fd, VIDIOC_QUERYCAP, &cap) < 0)
		err(1, "VIDIOC_QUERYCAP");
	if (strcmp((char *)cap.driver, "v4l2 loopback") ||
	    !(cap.capabilities & V4L2_CAP_DEVICE_CAPS) ||
	    !(cap.device_caps & V4L2_CAP_VIDEO_OUTPUT) ||
	    !(cap.device_caps & V4L2_CAP_EXT_PIX_FORMAT))
		errx(1, "Need a loopback output with extended pixel formats");

	/* Force layout changes so each test exercises the stored format. */
	if (ioctl(fd, VIDIOC_G_FMT, &current) < 0)
		err(1, "VIDIOC_G_FMT");
	pix.width = current.fmt.pix.width == 640 ? 320 : 640;

	/* These invalid values have valid low bytes. */
	invalid = pix;
	invalid.ycbcr_enc = V4L2_YCBCR_ENC_601 | 0x100;
	invalid.quantization = V4L2_QUANTIZATION_FULL_RANGE | 0x100;
#ifdef V4L2_MAP_XFER_FUNC_DEFAULT
	invalid.xfer_func = V4L2_XFER_FUNC_709 | 0x100;
#endif
	test_format(fd, &invalid, &pix);

	pix.width = 480;
	pix.colorspace = V4L2_COLORSPACE_SRGB;
	invalid = pix;
	invalid.colorspace = V4L2_COLORSPACE_BT878;
	test_format(fd, &invalid, &pix);

	/* A bad matrix must leave the other valid fields intact. */
	pix.width = 640;
	pix.colorspace = V4L2_COLORSPACE_REC709;
	pix.quantization = V4L2_QUANTIZATION_FULL_RANGE;
#ifdef V4L2_MAP_XFER_FUNC_DEFAULT
	pix.xfer_func = V4L2_XFER_FUNC_709;
#endif
	invalid = pix;
	invalid.ycbcr_enc = V4L2_YCBCR_ENC_709 | 0x100;
	test_format(fd, &invalid, &pix);

#ifdef V4L2_PIX_FMT_HSV24
	/* YUYV and HSV share the encoding field, but not its valid values. */
	pix.width = 480;
	invalid = pix;
	invalid.hsv_enc = V4L2_HSV_ENC_180;
	test_format(fd, &invalid, &pix);
	test_hsv(fd, pix, V4L2_PIX_FMT_HSV24);
	test_hsv(fd, pix, V4L2_PIX_FMT_HSV32);
#endif
	close(fd);
	return 0;
}
