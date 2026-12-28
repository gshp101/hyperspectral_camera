# Host tests of the calibration maths:  make -C esp32/test   (-j2 runs two at once)
CFLAGS ?= -O2 -g -Wall -Wextra -Wno-unused-parameter
TESTS = test_calib_math test_orientation test_optics
all: $(TESTS:%=run_%)
$(TESTS): %: %.c ../main/calib_math.c ../main/calib_math.h ../main/raw_unpack.h
	$(CC) $(CFLAGS) -I../main -o $@ $< ../main/calib_math.c -lm
run_%: %
	./$<
clean:
	rm -f $(TESTS)
.PHONY: all clean
.PRECIOUS: $(TESTS)
