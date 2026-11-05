# host.mk — kiểm tra C reference trên máy tính (gcc host + UBSan), không cần toolchain RISC-V.
#   make -f host.mk test        C reference vs tb/vectors, phải "0 errors"
#   make -f host.mk test_sa     như trên với phép nhân shift-add
#   make -f host.mk bench       bench_main.c chạy trên host; cột err phải toàn 0
HOSTCC ?= gcc
HFLAGS  = -O2 -Wall -Wextra -fsanitize=undefined -fno-sanitize-recover=all
VEC    ?= ../tb/vectors
SA_MAP  = -Dpid_sw_init=pid_sa_init -Dpid_sw_soft_reset=pid_sa_soft_reset \
          -Dpid_sw_step=pid_sa_step -Dpid_sw_step3=pid_sa_step3
B       = build_host

.PHONY: test test_sa bench clean
test:
	mkdir -p $(B)
	$(HOSTCC) $(HFLAGS) -o $(B)/test_host test_host.c pid_sw.c
	$(B)/test_host $(VEC)
test_sa:
	mkdir -p $(B)
	$(HOSTCC) $(HFLAGS) $(SA_MAP) -o $(B)/test_host_sa test_host.c pid_sw_sa.c
	$(B)/test_host_sa $(VEC)
bench:
	mkdir -p $(B)
	$(HOSTCC) $(HFLAGS) -DHOST -o $(B)/host_bench bench_main.c pid_sw.c pid_sw_sa.c pid_float.c
	$(B)/host_bench
clean:
	rm -rf $(B)
