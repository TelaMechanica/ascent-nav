# ascent-nav on-device localizer.
#   make            host build (./build/ascent_nav_localizer)
#   make cross      aarch64 build for the MAX/Pro (./build/ascent_nav_localizer.aarch64)
#   make test       build host + run the offline replay test (needs python3+pymavlink)
#   make clean
SRC    := src/mav_min.c src/ring_reader.c src/telem_src.c src/ekf.c src/localizer.c
CFLAGS := -O2 -std=gnu11 -Wall -Wextra -Isrc
LDLIBS := -lm
CROSS  ?= aarch64-linux-gnu-gcc

build/ascent_nav_localizer: $(SRC) src/ascent_nav.h | build
	$(CC) $(CFLAGS) $(SRC) -o $@ $(LDLIBS)

build/ascent_nav_localizer.aarch64: $(SRC) src/ascent_nav.h | build
	$(CROSS) $(CFLAGS) -static $(SRC) -o $@ $(LDLIBS)

build:
	mkdir -p build

.PHONY: cross test clean
cross: build/ascent_nav_localizer.aarch64
	@file $< || true

test: build/ascent_nav_localizer
	python3 test/gen_vectors.py build/replay_arc.csv --traj arc
	python3 test/gen_vectors.py build/replay_radial.csv --traj radial
	./build/ascent_nav_localizer --replay-csv build/replay_arc.csv    > build/out_arc.jsonl    2> build/sum_arc.txt
	./build/ascent_nav_localizer --replay-csv build/replay_radial.csv > build/out_radial.jsonl 2> build/sum_radial.txt
	python3 test/check.py build/sum_arc.txt build/sum_radial.txt

clean:
	rm -rf build
