# mcu-adversary black-box tests. Run from mcu-v5/adv.
#   make ref     - tests against the adversary's own reference (proves the tests)
#   make fw      - tests against the builder's firmware (adv_glue.c)
#   make mutants - each -m N flips one expectation; every one must FAIL
#   make vectors - check v5-vectors/mcu/*.txt
CC ?= cc
CFLAGS ?= -std=c11 -Wall -Wextra -Wno-unused-parameter -O1 -g -fsanitize=address,undefined -fno-omit-frame-pointer
FW = ..
FWSRC = $(FW)/main/fpga_spi_live/signalbench_fpga_link.c \
        $(FW)/main/fpga_spi_live/signalbench_link_records.c \
        $(FW)/main/fpga_spi_live/signalbench_fpga_ctl.c \
        $(FW)/main/fpga_spi_live/signalbench_v5_engine.c \
        $(FW)/main/signalbench_ble_control_proto.c
FWINC = -I$(FW)/main/fpga_spi_live -I$(FW)/main -I$(FW)/main/fpga_spi_live/tests/stubs
SUITES = link ble cmd fuzz

all: ref

test_adv_model: test_adv_model.c adv_model.c adv_model.h
	$(CC) $(CFLAGS) -o $@ test_adv_model.c adv_model.c

ref_%: test_adv_%.c adv_model.c adv_ref.c adv_model.h adv_mcu.h
	$(CC) $(CFLAGS) -DADV_REF -o $@ test_adv_$*.c adv_model.c adv_ref.c

fw_%: test_adv_%.c adv_model.c adv_glue.c adv_model.h adv_mcu.h $(FWSRC)
	$(CC) $(CFLAGS) $(FWINC) -o $@ test_adv_$*.c adv_model.c adv_glue.c $(FWSRC)

test_adv_vectors: test_adv_vectors.c adv_model.c
	$(CC) $(CFLAGS) -o $@ test_adv_vectors.c adv_model.c

ref: test_adv_model $(addprefix ref_,$(SUITES))
	@rc=0; ./test_adv_model || rc=1; for s in $(SUITES); do ./ref_$$s || rc=1; done; exit $$rc

FWSUITES = $(SUITES) e2e
fw: $(addprefix fw_,$(FWSUITES))
	@rc=0; for s in $(FWSUITES); do ./fw_$$s || rc=1; done; exit $$rc

# firmware-only mutants (e2e)
FWMUTANTS = link:1 link:2 link:3 ble:1 ble:2 ble:3 ble:4 ble:5 cmd:1 e2e:1 e2e:2 e2e:3 e2e:4
fwmutants: $(addprefix fw_,$(FWSUITES))
	@ok=1; for m in $(FWMUTANTS); do s=$${m%%:*}; n=$${m##*:}; \
	  b=$$(./fw_$$s 2>&1 | grep -c FAIL); x=$$(./fw_$$s -m $$n 2>&1 | grep -c FAIL); \
	  if [ $$x -gt $$b ]; then echo "mutant $$m killed ($$b -> $$x failing checks)"; \
	  else echo "MUTANT $$m SURVIVED"; ok=0; fi; done; test $$ok = 1

# mutation: suite:N pairs; each must exit non-zero
MUTANTS = link:1 link:2 link:3 ble:1 ble:2 ble:3 ble:4 ble:5 cmd:1
mutants: $(addprefix ref_,$(SUITES))
	@ok=1; for m in $(MUTANTS); do s=$${m%%:*}; n=$${m##*:}; \
	  if ./ref_$$s -m $$n >/dev/null 2>&1; then echo "MUTANT $$m SURVIVED"; ok=0; \
	  else echo "mutant $$m killed"; fi; done; test $$ok = 1

# planted bugs in the reference: suite:bug; each must make the suite FAIL
BUGS = link:1 link:2 link:3 link:4 ble:5 ble:6 link:7 link:8 cmd:9 cmd:10 fuzz:3 fuzz:4 fuzz:7 fuzz:10 cmd:11
bugs: $(addprefix ref_,$(SUITES))
	@ok=1; for m in $(BUGS); do s=$${m%%:*}; n=$${m##*:}; \
	  if ADV_BUG=$$n ./ref_$$s >/dev/null 2>&1; then echo "BUG $$m NOT CAUGHT"; ok=0; \
	  else echo "bug $$m caught: $$(ADV_BUG=$$n ./ref_$$s 2>&1 | grep -c FAIL) failing checks"; fi; done; test $$ok = 1

vectors: test_adv_vectors
	./test_adv_vectors $(wildcard ../../v5-vectors/mcu/*.txt)

clean:
	rm -f test_adv_model test_adv_vectors ref_* fw_*

.PHONY: all ref fw fwmutants mutants bugs vectors clean
