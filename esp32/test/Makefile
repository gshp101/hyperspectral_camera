# Host tests of the calibration maths and the scan database:  make -C esp32/test   (-j2 runs two at once)
CFLAGS ?= -O2 -g -Wall -Wextra -Wno-unused-parameter
TESTS = test_calib_math test_orientation test_optics
all: $(TESTS:%=run_%) run_test_scan_db run_test_huff_deflate
run_test_scan_db:
	python3 test_scan_db.py
$(TESTS): %: %.c ../main/calib_math.c ../main/calib_math.h ../main/raw_unpack.h
	$(CC) $(CFLAGS) -I../main -o $@ $< ../main/calib_math.c -lm
test_huff_deflate: test_huff_deflate.c ../main/huff_deflate.c ../main/huff_deflate.h
	$(CC) $(CFLAGS) -I../main -o $@ $< ../main/huff_deflate.c -lz
run_%: %
	./$<
clean:
	rm -f $(TESTS) test_huff_deflate
.PHONY: all clean run_test_scan_db
.PRECIOUS: $(TESTS)
