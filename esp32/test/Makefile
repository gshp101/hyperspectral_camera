# Host test of the calibration maths:  make -C esp32/test
CFLAGS ?= -O2 -g -Wall -Wextra -Wno-unused-parameter
test_calib_math: test_calib_math.c ../main/calib_math.c ../main/calib_math.h ../main/raw_unpack.h
	$(CC) $(CFLAGS) -I../main -o $@ test_calib_math.c ../main/calib_math.c -lm
	./$@
clean:
	rm -f test_calib_math
.PHONY: clean
