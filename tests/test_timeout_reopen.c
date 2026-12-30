// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * Run on a fresh, dedicated v4l2loopback device with no other openers.
 * This changes the format and controls. Use a new device for each mode.
 *   make test_timeout_reopen
 *   ./test_timeout_reopen /dev/video42 direct
 *   ./test_timeout_reopen /dev/video42 poll
 */
#include <errno.h>
#include <fcntl.h>
#include <linux/videodev2.h>
#include <poll.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/ioctl.h>
#include <time.h>
#include <unistd.h>

#define CID_BASE (V4L2_CID_USER_BASE | 0xf000)
#define CHECK(expr) check((expr), #expr)

static void check(long result, const char *operation)
{
	if (result < 0) {
		perror(operation);
		exit(EXIT_FAILURE);
	}
}

static long long now_ms(void)
{
	struct timespec ts;

	CHECK(clock_gettime(CLOCK_MONOTONIC, &ts));
	return (long long)ts.tv_sec * 1000 + ts.tv_nsec / 1000000;
}

static void control(int fd, unsigned int id, int value)
{
	struct v4l2_control ctrl = { .id = id, .value = value };

	CHECK(ioctl(fd, VIDIOC_S_CTRL, &ctrl));
}

int main(int argc, char **argv)
{
	struct v4l2_capability cap = { 0 };
	struct v4l2_format fmt = { .type = V4L2_BUF_TYPE_VIDEO_OUTPUT };
	struct pollfd pfd = { .events = POLLIN };
	unsigned char *buf;
	size_t size;
	long long start, deadline;
	int fd, use_poll, frames = 0, notified = 0;

	if (argc != 3 ||
	    (strcmp(argv[2], "direct") && strcmp(argv[2], "poll"))) {
		fprintf(stderr, "usage: %s <disposable-device> direct|poll\n",
			argv[0]);
		return 2;
	}
	use_poll = !strcmp(argv[2], "poll");
	fd = open(argv[1], O_RDWR);
	CHECK(fd);
	CHECK(ioctl(fd, VIDIOC_QUERYCAP, &cap));
	if (strcmp((const char *)cap.driver, "v4l2 loopback")) {
		fprintf(stderr, "expected a v4l2loopback device\n");
		return 2;
	}
	fmt.fmt.pix.width = 320;
	fmt.fmt.pix.height = 240;
	fmt.fmt.pix.pixelformat = V4L2_PIX_FMT_YUYV;
	fmt.fmt.pix.field = V4L2_FIELD_NONE;
	CHECK(ioctl(fd, VIDIOC_S_FMT, &fmt));
	size = fmt.fmt.pix.sizeimage;
	if (!size)
		return 2;
	control(fd, CID_BASE, 1);     /* keep_format */
	control(fd, CID_BASE + 1, 0); /* sustain_framerate */
	control(fd, CID_BASE + 2, 100); /* timeout in ms */
	CHECK(close(fd));

	/* The last close deleted the timers. Only a reader reopens. */
	buf = malloc(size);
	if (!buf)
		return 1;
	pfd.fd = open(argv[1], O_RDONLY | O_NONBLOCK);
	CHECK(pfd.fd);
	start = now_ms();
	deadline = start + 1500;
	/* The initial read starts file I/O. Calling poll after EAGAIN
	 * can start the timers, so exercise direct retries separately. */
	while (frames < 2 && now_ms() < deadline) {
		ssize_t n = read(pfd.fd, buf, size);

		if (n < 0 && errno == EAGAIN) {
			if (use_poll) {
				int rc = poll(&pfd, 1, 1000);

				CHECK(rc);
				if (!rc || !(pfd.revents & POLLIN)) {
					fprintf(stderr, "no POLLIN (revents=%#x)\n",
						pfd.revents);
					return 1;
				}
				notified = 1;
			} else {
				usleep(2000);
			}
			continue;
		}
		CHECK(n);
		if ((size_t)n != size) {
			fprintf(stderr, "short frame: %zd/%zu\n", n, size);
			return 1;
		}
		printf("%s frame %d at %lld ms\n", argv[2], ++frames,
		       now_ms() - start);
	}
	CHECK(close(pfd.fd));
	free(buf);
	if (use_poll && !notified) {
		fprintf(stderr, "no poll readiness observed\n");
		return 1;
	}
	if (frames != 2)
		fprintf(stderr, "timed out with %d/2 frames\n", frames);
	return frames == 2 ? 0 : 1;
}
