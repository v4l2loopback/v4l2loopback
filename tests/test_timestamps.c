/* Run on an idle v4l2loopback device with sustain_framerate=1 and
 * timeout=0. Only buffer metadata is inspected.
 */
#include <fcntl.h>
#include <linux/videodev2.h>
#include <poll.h>
#include <stdio.h>
#include <stdlib.h>
#include <sys/ioctl.h>
#include <unistd.h>

#define CHECK(expr) do { if ((expr) < 0) { perror(#expr); exit(1); } } while (0)

static int stream(const char *path, enum v4l2_buf_type type)
{
	struct v4l2_requestbuffers req = {
		.type = type, .memory = V4L2_MEMORY_MMAP, .count = 1
	};
	int fd = open(path, O_RDWR | O_NONBLOCK);

	CHECK(fd);
	CHECK(ioctl(fd, VIDIOC_REQBUFS, &req));
	return fd;
}

static long long timestamp(const struct v4l2_buffer *b)
{
	return b->timestamp.tv_sec * 1000000LL + b->timestamp.tv_usec;
}

static int test_frame(int out, int in, int copy)
{
	struct v4l2_buffer src = {
		.type = V4L2_BUF_TYPE_VIDEO_OUTPUT, .memory = V4L2_MEMORY_MMAP
	};
	struct v4l2_buffer dst = {
		.type = V4L2_BUF_TYPE_VIDEO_CAPTURE, .memory = V4L2_MEMORY_MMAP
	};
	struct pollfd p = { .fd = in, .events = POLLIN };
	unsigned int clock = copy ? V4L2_BUF_FLAG_TIMESTAMP_COPY :
				    V4L2_BUF_FLAG_TIMESTAMP_MONOTONIC;
	long long original, previous;
	int i;

	CHECK(ioctl(out, VIDIOC_QUERYBUF, &src));
	src.bytesused = src.length;
	src.timestamp.tv_sec = copy ? 1234 : 0;
	src.timestamp.tv_usec = copy ? 567890 : 0;
	CHECK(ioctl(out, VIDIOC_QBUF, &src));
	original = previous = timestamp(&src);
	if (copy && original != 1234567890LL)
		return 1;
	if (!copy) {
		CHECK(ioctl(out, VIDIOC_STREAMON, &src.type));
		CHECK(ioctl(in, VIDIOC_QBUF, &dst));
		CHECK(ioctl(in, VIDIOC_STREAMON, &dst.type));
	}
	for (i = 0; i < 3; i++) {
		if (poll(&p, 1, 2000) != 1 || !(p.revents & POLLIN)) {
			fprintf(stderr, "No frame. Check sustain_framerate.\n");
			return 1;
		}
		CHECK(ioctl(in, VIDIOC_DQBUF, &dst));
		printf("copy=%d frame=%d seq=%u timestamp=%lld\n",
		       copy, i, dst.sequence, timestamp(&dst));
		if ((dst.flags & V4L2_BUF_FLAG_TIMESTAMP_MASK) != clock ||
		    dst.sequence != src.sequence ||
		    ((copy || !i) ? timestamp(&dst) != original :
				    timestamp(&dst) <= previous))
			return 1;
		previous = timestamp(&dst);
		CHECK(ioctl(in, VIDIOC_QBUF, &dst));
	}
	/* A capture dequeue must not retimestamp the shared buffer. */
	CHECK(ioctl(out, VIDIOC_DQBUF, &src));
	return timestamp(&src) != original;
}

int main(int argc, char **argv)
{
	int in, out, failed;

	if (argc != 2) {
		fprintf(stderr, "Usage: %s /dev/videoN\n", argv[0]);
		return 2;
	}
	out = stream(argv[1], V4L2_BUF_TYPE_VIDEO_OUTPUT);
	in = stream(argv[1], V4L2_BUF_TYPE_VIDEO_CAPTURE);
	failed = test_frame(out, in, 0) || test_frame(out, in, 1);
	close(in);
	close(out);
	return failed;
}
