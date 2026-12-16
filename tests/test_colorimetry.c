// SPDX-License-Identifier: GPL-2.0-or-later
/* Run on an idle loopback device with keep_format off and two openers. */

#include <fcntl.h>
#include <linux/videodev2.h>
#include <stdio.h>
#include <string.h>
#include <sys/ioctl.h>
#include <unistd.h>

static int check_format(const char *op, const struct v4l2_pix_format *got,
			const struct v4l2_pix_format *want)
{
	int failed = 0;

#define CHECK(field)                                                        \
	do {                                                                \
		if (got->field != want->field) {                            \
			fprintf(stderr, "%s %s: got %u, expected %u\n", op, \
				#field, got->field, want->field);           \
			failed = 1;                                         \
		}                                                           \
	} while (0)
	CHECK(width);
	CHECK(height);
	CHECK(pixelformat);
	CHECK(colorspace);
	CHECK(ycbcr_enc);
	CHECK(quantization);
#ifdef V4L2_MAP_XFER_FUNC_DEFAULT
	CHECK(xfer_func);
#endif
#undef CHECK
	return failed;
}

static int set_and_check(int fd, enum v4l2_buf_type type,
			 const struct v4l2_pix_format *request,
			 const struct v4l2_pix_format *want)
{
	struct v4l2_format fmt = { .type = type };
	struct v4l2_format readback = { .type = type };
	int failed;

	fmt.fmt.pix = *request;
	if (ioctl(fd, VIDIOC_TRY_FMT, &fmt) < 0) {
		perror("VIDIOC_TRY_FMT");
		return 1;
	}
	failed = check_format("TRY_FMT", &fmt.fmt.pix, want);

	/* Pass the original request, even if TRY_FMT corrected it. */
	fmt.fmt.pix = *request;
	if (ioctl(fd, VIDIOC_S_FMT, &fmt) < 0) {
		perror("VIDIOC_S_FMT");
		return 1;
	}
	failed |= check_format("S_FMT", &fmt.fmt.pix, want);
	if (ioctl(fd, VIDIOC_G_FMT, &readback) < 0) {
		perror("VIDIOC_G_FMT");
		return 1;
	}
	return failed | check_format("G_FMT", &readback.fmt.pix, want);
}

static int get_keep_format(int fd, struct v4l2_control *ctrl)
{
	struct v4l2_queryctrl query = { .id = V4L2_CTRL_FLAG_NEXT_CTRL };

	while (ioctl(fd, VIDIOC_QUERYCTRL, &query) == 0) {
		if (!strcmp((const char *)query.name, "keep_format")) {
			ctrl->id = query.id;
			return ioctl(fd, VIDIOC_G_CTRL, ctrl);
		}
		query.id |= V4L2_CTRL_FLAG_NEXT_CTRL;
	}
	return -1;
}

static int check_keep_format(int fd, struct v4l2_control ctrl,
			     const struct v4l2_pix_format *request,
			     const struct v4l2_pix_format *want)
{
	int failed;

	ctrl.value = 1;
	if (ioctl(fd, VIDIOC_S_CTRL, &ctrl) < 0) {
		perror("enable keep_format");
		return 1;
	}
	failed = set_and_check(fd, V4L2_BUF_TYPE_VIDEO_OUTPUT, request, want);
	ctrl.value = 0;
	if (ioctl(fd, VIDIOC_S_CTRL, &ctrl) < 0) {
		perror("disable keep_format");
		return 1;
	}
	return failed;
}

static int check_capture(int fd, const char *path,
			 const struct v4l2_pix_format *request,
			 const struct v4l2_pix_format *want)
{
	struct v4l2_requestbuffers buffers = {
		.type = V4L2_BUF_TYPE_VIDEO_OUTPUT,
		.memory = V4L2_MEMORY_MMAP,
		.count = 1,
	};
	int reader, failed = 1;

	/* With exclusive_caps, capture becomes available only on STREAMON. */
	if (ioctl(fd, VIDIOC_REQBUFS, &buffers) < 0 ||
	    ioctl(fd, VIDIOC_STREAMON, &buffers.type) < 0) {
		perror("start output");
		return 1;
	}
	reader = open(path, O_RDWR);
	if (reader < 0) {
		perror("open capture");
		return 1;
	}
	/* Negotiate on the capture fd before querying its format. */
	if (set_and_check(reader, V4L2_BUF_TYPE_VIDEO_CAPTURE, want, want))
		goto out;

	/* Leave capture holding the format while output renegotiates. */
	buffers.count = 0;
	if (ioctl(fd, VIDIOC_REQBUFS, &buffers) < 0) {
		perror("release output buffers");
		goto out;
	}
	failed = set_and_check(fd, V4L2_BUF_TYPE_VIDEO_OUTPUT, request, want);
out:
	close(reader);
	return failed;
}

int main(int argc, char **argv)
{
	struct v4l2_capability cap = { 0 };
	struct v4l2_control keep = { 0 };
	struct v4l2_pix_format pix = {
		.width = 640,
		.height = 480,
		.pixelformat = V4L2_PIX_FMT_YUYV,
		.priv = V4L2_PIX_FMT_PRIV_MAGIC,
		.colorspace = V4L2_COLORSPACE_REC709,
		.ycbcr_enc = V4L2_YCBCR_ENC_601,
		.quantization = V4L2_QUANTIZATION_LIM_RANGE,
#ifdef V4L2_MAP_XFER_FUNC_DEFAULT
		.xfer_func = V4L2_XFER_FUNC_709,
#endif
	};
	const struct v4l2_pix_format initial = pix;
	struct v4l2_format seed = { .type = V4L2_BUF_TYPE_VIDEO_OUTPUT };
	int fd, result = 1;

	if (argc != 2) {
		fprintf(stderr, "Usage: %s /dev/videoN\n", argv[0]);
		return 1;
	}
	fd = open(argv[1], O_RDWR);
	if (fd < 0) {
		perror(argv[1]);
		return 1;
	}
	if (ioctl(fd, VIDIOC_QUERYCAP, &cap) < 0) {
		perror("VIDIOC_QUERYCAP");
		goto out;
	}
	if (strcmp((char *)cap.driver, "v4l2 loopback") ||
	    !(cap.capabilities & V4L2_CAP_DEVICE_CAPS) ||
	    !(cap.device_caps & V4L2_CAP_VIDEO_OUTPUT) ||
	    !(cap.device_caps & V4L2_CAP_EXT_PIX_FORMAT)) {
		fprintf(stderr,
			"Need a loopback output with extended pixel formats\n");
		goto out;
	}
	if (get_keep_format(fd, &keep) < 0) {
		perror("read keep_format");
		goto out;
	}
	if (keep.value) {
		fprintf(stderr, "Run with keep_format disabled\n");
		goto out;
	}

	/* Force a layout change so even an unfixed driver stores BT.601. */
	seed.fmt.pix = pix;
	seed.fmt.pix.width = 320;
	if (ioctl(fd, VIDIOC_S_FMT, &seed) < 0) {
		perror("seed VIDIOC_S_FMT");
		goto out;
	}
	if (set_and_check(fd, V4L2_BUF_TYPE_VIDEO_OUTPUT, &pix, &pix))
		goto out;

	/* Change only the matrix, keeping the primaries and transfer. */
	pix.ycbcr_enc = V4L2_YCBCR_ENC_709;
	if (set_and_check(fd, V4L2_BUF_TYPE_VIDEO_OUTPUT, &pix, &pix) ||
	    check_keep_format(fd, keep, &initial, &pix) ||
	    check_capture(fd, argv[1], &initial, &pix))
		goto out;

	pix.colorspace = V4L2_COLORSPACE_SRGB;
	pix.quantization = V4L2_QUANTIZATION_FULL_RANGE;
#ifdef V4L2_MAP_XFER_FUNC_DEFAULT
	pix.xfer_func = V4L2_XFER_FUNC_SRGB;
#endif
	result = set_and_check(fd, V4L2_BUF_TYPE_VIDEO_OUTPUT, &pix, &pix);
out:
	close(fd);
	return result;
}
