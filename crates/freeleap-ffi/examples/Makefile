# Build the C examples against the freeleap staticlib.
#
# From the repository root:
#
#   cargo build -p freeleap-ffi            # produces target/debug/libfreeleap.a
#   make -C crates/freeleap-ffi/examples   # builds replay_demo + replay_smoke
#   make -C crates/freeleap-ffi/examples run    # runs replay_demo on the sample fixture
#   make -C crates/freeleap-ffi/examples smoke  # runs replay_smoke on fixtures/tiny.flr
#
# If you build with a custom CARGO_TARGET_DIR, pass it as TARGET_DIR=… ;
# for a release build pass PROFILE=release.

CRATE_DIR  := $(abspath $(dir $(lastword $(MAKEFILE_LIST)))/..)
REPO_ROOT  := $(abspath $(CRATE_DIR)/../..)
PROFILE    ?= debug
TARGET_DIR ?= $(REPO_ROOT)/target
STATICLIB  := $(TARGET_DIR)/$(PROFILE)/libfreeleap.a

CC       ?= cc
CFLAGS   ?= -std=c11 -Wall -Wextra -O2
CPPFLAGS += -I$(CRATE_DIR)/include

# System libraries required by the Rust runtime + the nusb USB backend.
UNAME_S := $(shell uname -s)
ifeq ($(UNAME_S),Darwin)
LDLIBS += -framework CoreFoundation -framework IOKit
else
LDLIBS += -lpthread -ldl -lm
endif

.PHONY: all run smoke clean

all: replay_demo replay_smoke

replay_demo: replay_demo.c $(STATICLIB)
	$(CC) $(CFLAGS) $(CPPFLAGS) $< $(STATICLIB) $(LDLIBS) -o $@

replay_smoke: replay_smoke.c $(STATICLIB)
	$(CC) $(CFLAGS) $(CPPFLAGS) $< $(STATICLIB) $(LDLIBS) -o $@

$(STATICLIB):
	cd $(REPO_ROOT) && cargo build -p freeleap-ffi

run: replay_demo
	./replay_demo $(REPO_ROOT)/fixtures/sample-640x120.flr

smoke: replay_smoke
	./replay_smoke $(REPO_ROOT)/fixtures/tiny.flr

clean:
	rm -f replay_demo replay_smoke
