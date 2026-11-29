CC      := gcc
CFLAGS  := -O2 -Wall

LIB_SRCS := dshot_esc.c dshot.c dshot_telem.c
LIB_HDRS := dshot_esc.h dshot.h dshot_telem.h

all: dshot_test dshot_telem_test dshot_bidir_bench

dshot_test: dshot_test.c $(LIB_SRCS) $(LIB_HDRS)
	$(CC) $(CFLAGS) -o $@ dshot_test.c $(LIB_SRCS)

dshot_telem_test: dshot_telem_test.c dshot_telem.c dshot_telem.h
	$(CC) $(CFLAGS) -o $@ dshot_telem_test.c dshot_telem.c

dshot_bidir_bench: dshot_bidir_bench.c dshot.c dshot.h dshot_telem.c dshot_telem.h
	$(CC) $(CFLAGS) -o $@ dshot_bidir_bench.c dshot.c dshot_telem.c

example: quad_example

quad_example: examples/quad_example.c $(LIB_SRCS) $(LIB_HDRS)
	$(CC) $(CFLAGS) -I. -o $@ examples/quad_example.c $(LIB_SRCS)

clean:
	rm -f dshot_test dshot_telem_test dshot_bidir_bench quad_example

.PHONY: all example clean
