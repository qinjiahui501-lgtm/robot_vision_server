CC     = gcc
CFLAGS = -O2 -g -Wall -Wextra -pthread

video_server: video_server.c camera.c image_process.c test_uart.c
	$(CC) $(CFLAGS) $^ -o $@

clean:
	rm -f video_server
