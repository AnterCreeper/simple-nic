# simple-nic: KR260 10G NIC — standalone build entry point.
#
# IP building blocks and their Python RTL generators are vendored under ip/.
# Pre-generated XLS mover cores live in rtl/xls/, so normal builds and
# simulations do NOT require SiliconAIO or the XLS toolchain.

.DEFAULT_GOAL := help

PYTHON     ?= python3
IP         := $(CURDIR)/ip

# Vivado (2022.2 or newer; k26 is not supported by 2021.x). Override with
# e.g. VIVADO=/opt/xilinx/Vivado/2022.2/bin/vivado.
VIVADO     ?= vivado

# Optional remote build host for `make bit` / `make gen` (use `make bit-local`
# / `make gen-local` to build on this machine without rsync/ssh).
BUILD_HOST ?=
BUILD_DIR  ?= /tmp/simple-nic-build

# Board endpoints, used only by `make deploy`. KRIA_KEY is optional (omit to
# use ssh-agent or default keys).
KRIA_HOST  ?= ubuntu@kria.local
KRIA_KEY   ?=
SSH_OPTS    = $(if $(KRIA_KEY),-i $(KRIA_KEY),)
KRIA_SSH   ?= ssh $(SSH_OPTS) $(KRIA_HOST)
KRIA       ?= $(KRIA_SSH)
APP        := simple_nic

# XLS toolchain, used only by `make xls` (not needed for stage/sim/bit).
XLS_ROOT ?= /opt/xls
XLS_RUN  ?=
XLS_IR_CONVERTER ?= $(XLS_ROOT)/bazel-bin/xls/dslx/ir_convert/ir_converter_main
XLS_OPT ?= $(XLS_ROOT)/bazel-bin/xls/tools/opt_main
XLS_CODEGEN ?= $(XLS_ROOT)/bazel-bin/xls/tools/codegen_main
XLS_DSLX_STDLIB ?= $(XLS_ROOT)/xls/dslx/stdlib
XLS_DELAY_MODEL ?= unit
XLS_PIPELINE_STAGES ?= 2

.PHONY: help all stage xls sim bit bit-local gen gen-local dtbo deploy deploy-prebuilt clean

help:
	@printf '%s\n' 'simple-nic: KR260 10G NIC (PL RTL + Linux driver)'
	@printf '%s\n' ''
	@printf '%s\n' '  make stage      stage IP RTL + pre-generated mover cores into build/assets/'
	@printf '%s\n' '  make sim        Icarus + cocotb suite against the staged RTL'
	@printf '%s\n' '  make bit-local  full Vivado bitstream build on this machine'
	@printf '%s\n' '  make gen-local  Vivado block-design generation check on this machine'
	@printf '%s\n' '  make bit        full Vivado bitstream build on BUILD_HOST (ssh/rsync)'
	@printf '%s\n' '  make gen        Vivado block-design generation check on BUILD_HOST'
	@printf '%s\n' '  make dtbo       device-tree overlay only'
	@printf '%s\n' '  make deploy     build dtbo + use build/vivado bit.bin to deploy (needs make bit)'
	@printf '%s\n' '  make deploy-prebuilt  one-click deploy of the checked-in prebuilt/ kit'
	@printf '%s\n' '  make xls        regenerate rtl/xls/*.sv from rtl/*.x (needs XLS)'
	@printf '%s\n' ''
	@printf '%s\n' 'Overridable knobs: PYTHON, VIVADO, BUILD_HOST, BUILD_DIR, KRIA_HOST,'
	@printf '%s\n' '  KRIA_KEY, XLS_ROOT, XLS_RUN, XLS_DELAY_MODEL, XLS_PIPELINE_STAGES.'

all: stage

# Board integration build: the KR260 PL bitstream needs a Vivado block design
# (ZynqMP PS -> HPM0_FPD -> regmap). Vivado 2022.2+ is required for the k26
# part; the bitstream + dtbo are loaded on the board via xmutil.

stage:
	rm -rf build/assets
	mkdir -p build/assets
	cp $(IP)/axil-regmap/rtl/axil_regmap.v build/assets/
	cp $(IP)/i2c-host/rtl/i2c_host.v build/assets/
	# axi-dma-engine v5: AXI4 binding modules + dma-core + behavioral
	# dma_rsp_ram. The response storage is internal (dma_rsp_plane), so
	# there is no external response queue to stage.
	mkdir -p build/gen/axi-dma-engine/rtl
	cp $(IP)/axi-dma-engine/rtl/*.v build/gen/axi-dma-engine/rtl/
	cp $(IP)/dma-core/rtl/*.v build/gen/axi-dma-engine/rtl/
	$(PYTHON) $(IP)/dma-core/generate_ram.py \
	  --module dma_rsp_ram --window-bytes 16 --max-req 1024 --rtag-w 16 \
	  --n-rd 3 --credit-win 256 --latency 1 \
	  --output build/gen/axi-dma-engine/dma_rsp_ram.sv
	$(PYTHON) $(IP)/dma-core/generate_tag_ram.py \
	  --module dma_tag_ram --depth 32 --data-width 62 \
	  --output build/gen/axi-dma-engine/dma_tag_ram.sv
	cp build/gen/axi-dma-engine/rtl/*.v build/assets/
	cp build/gen/axi-dma-engine/dma_rsp_ram.sv build/assets/
	cp build/gen/axi-dma-engine/dma_tag_ram.sv build/assets/
	# NIC pipeline: mover wrappers + pre-generated XLS cores (make xls to regen)
	cp rtl/nic_tx_mover_wb.v build/assets/
	cp rtl/nic_rx_mover_wb.v build/assets/
	cp rtl/xls/nic_tx_mover_core.sv build/assets/
	cp rtl/xls/nic_rx_mover_core.sv build/assets/
	cp rtl/tb_ram_1r1w.sv build/assets/
	cp rtl/tb_macro_1r1w.sv build/assets/
	# 10G MAC + 10GBASE-R PCS + GTH PMA (eth-if10/macphy10_top over the
	# eth-macphy10 IP: wrappers + register citizens + vendored verilog-ethernet).
	cp $(IP)/eth-macphy10/rtl/*.v build/assets/
	cp $(IP)/eth-if10/rtl/macphy10_top.sv build/assets/
	cp $(IP)/eth-if10/rtl/macphy10_rx_cdc.sv build/assets/
	# PMA: behavioral stub for sim (serdes loopback), real gtwizard wrapper
	# for the bitstream (instantiates the gt_10ge IP generated in the BD).
	cp $(IP)/eth-macphy10/sim/pma10_us_gt_stub.v build/assets/
	cp $(IP)/eth-macphy10/rtl/pma/pma10_us_gt.v build/assets/
	cp $(IP)/eth-macphy10/rtl/pma/us_gth/gt_10ge.tcl build/assets/
	# 128b packet buffers in the HOST domain (100 MHz):
	# 256 blocks x 8 words x 128b = 32 KiB per direction, 128B blocks
	# preserved for the mover windows. The MAC side is 64b at 156.25 MHz
	# behind the built-in CDC + gearbox (mac_fifo): 156.25*64 <= 100*128.
	$(PYTHON) $(IP)/eth-ibuf/generate.py \
		--module nic_ingress_buffer \
		--num-blocks 256 --block-words 8 --data-width 128 --mac-data-width 64 \
		--max-frame-bytes 9000 --hdr-ext-entries 4 --hdr-ext-bytes 50 \
		--adapter adapters/behav-1r1w.yaml --macro nkl_payload_128x2048 \
		--mac-fifo nic_rx_mac_cdc --clk-mhz 100 --mac-clk-mhz 156.25 \
		--next-ram tb_next_ram --rctx-ram tb_rctx_ram \
		--ftab-ram tb_ftab_ram --id-ram tb_id_ram \
		--phv-fifo nic_ibuf_phv_fifo --output build/assets/nic_ingress_buffer.sv
	$(PYTHON) $(IP)/eth-ebuf/generate.py \
		--module nic_egress_buffer \
		--num-blocks 256 --block-words 8 --data-width 128 --mac-data-width 64 \
		--max-frame-bytes 9000 --hdr-rep-entries 1 --hdr-rep-bytes 2 \
		--adapter adapters/behav-1r1w.yaml --macro nkl_payload_128x2048 \
		--mac-fifo nic_tx_mac_cdc --clk-mhz 100 --mac-clk-mhz 156.25 \
		--next-ram tb_next_ram --ctx-ram tb_ctx_ram --len-ram tb_len_ram \
		--block-fifo nic_ebuf_free_fifo --seal-fifo nic_ebuf_seal_fifo \
		--output build/assets/nic_egress_buffer.sv
	# Buffer queue FIFOs: FWFT pointer-RAM macro backend (lookahead read).
	$(PYTHON) $(IP)/stream-sync-fifo/generate.py \
		--module nic_ibuf_phv_fifo --depth 256 --data-width 472 --backend macro \
		--adapter adapters/behav-1r1w.yaml --macro nkl_fifo_472x256 \
		--output build/assets/nic_ibuf_phv_fifo.sv
	$(PYTHON) $(IP)/stream-sync-fifo/generate.py \
		--module nic_ebuf_free_fifo --depth 256 --data-width 8 --backend macro \
		--adapter adapters/behav-1r1w.yaml --macro nkl_fifo_8x256 \
		--output build/assets/nic_ebuf_free_fifo.sv
	$(PYTHON) $(IP)/stream-sync-fifo/generate.py \
		--module nic_ebuf_seal_fifo --depth 256 --data-width 63 --backend macro \
		--adapter adapters/behav-1r1w.yaml --macro nkl_fifo_64x256 \
		--output build/assets/nic_ebuf_seal_fifo.sv
	# Per-queue free-buffer / descriptor record FIFOs inside the movers.
	# Depth must cover a whole submission ring so a multi-queue gather
	# cannot deadlock the engine's merged output stream.
	$(PYTHON) $(IP)/stream-sync-fifo/generate.py \
		--module nic_tx_rec_fifo --depth 256 --data-width 128 --backend macro \
		--adapter adapters/behav-1r1w.yaml --macro nkl_fifo_128x256 \
		--output build/assets/nic_tx_rec_fifo.sv
	$(PYTHON) $(IP)/stream-sync-fifo/generate.py \
		--module nic_rx_rec_fifo --depth 512 --data-width 128 --backend macro \
		--adapter adapters/behav-1r1w.yaml --macro nkl_fifo_128x512 \
		--output build/assets/nic_rx_rec_fifo.sv
	# MAC-side seams for the buffers' built-in CDC (mac_fifo): ebuf carries
	# {last,keep,data} = 145b; ibuf carries {err,last,keep,data} = 146b.
	$(PYTHON) $(IP)/stream-async-fifo/generate.py \
		--module nic_tx_mac_cdc --depth 8 --data-width 145 --storage ff \
		--output build/assets/nic_tx_mac_cdc.sv
	$(PYTHON) $(IP)/stream-async-fifo/generate.py \
		--module nic_rx_mac_cdc --depth 8 --data-width 146 --storage ff \
		--output build/assets/nic_rx_mac_cdc.sv
	# AXI-Lite CDC into macphy10_top's mac_clk shell (rtl/axil_cdc.v).
	$(PYTHON) $(IP)/stream-async-fifo/generate.py \
		--module axil_cdc_fifo --depth 4 --data-width 36 --storage ff \
		--output build/assets/axil_cdc_fifo.sv
	# Host-ring SQ/CQ engines (named pcie-* for historical reasons; used
	# over AXI here on the KR260 AXI validation platform).
	cp $(IP)/pcie-sq-engine/rtl/pcie_sq_engine.v build/assets/pcie_sq_engine.sv
	cp $(IP)/pcie-cq-engine/rtl/pcie_cq_engine.v build/assets/pcie_cq_engine.sv
	$(PYTHON) $(IP)/stream-sync-fifo/generate.py \
		--module pcie_sq_rec_fifo --depth 32 --data-width 130 --backend shift \
		--output build/assets/pcie_sq_rec_fifo.sv

# Regenerate the DSLX mover cores into rtl/xls/ (commit the result so normal
# users never need XLS or bazel).
xls:
	mkdir -p build/xls/txm build/xls/rxm rtl/xls
	$(XLS_RUN) "$(XLS_IR_CONVERTER)" rtl/nic_tx_mover_core.x \
	  --top=TxCore --dslx_stdlib_path="$(XLS_DSLX_STDLIB)" \
	  --output_file=build/xls/txm/raw.ir > build/xls/txm/convert.log 2>&1
	$(XLS_RUN) "$(XLS_OPT)" build/xls/txm/raw.ir \
	  --output_path=build/xls/txm/opt.ir > build/xls/txm/opt.log 2>&1
	$(XLS_RUN) "$(XLS_CODEGEN)" --generator=pipeline \
	  --pipeline_stages=$(XLS_PIPELINE_STAGES) \
	  --delay_model="$(XLS_DELAY_MODEL)" --module_name=nic_tx_mover_core \
	  --reset=rst_n --reset_active_low=true --reset_asynchronous=true \
	  --reset_data_path=true --streaming_channel_data_suffix=_data \
	  --streaming_channel_valid_suffix=_valid \
	  --streaming_channel_ready_suffix=_ready \
	  --output_verilog_path=rtl/xls/nic_tx_mover_core.sv \
	  build/xls/txm/opt.ir > build/xls/txm/codegen.log 2>&1
	$(XLS_RUN) "$(XLS_IR_CONVERTER)" rtl/nic_rx_mover_core.x \
	  --top=RxCore --dslx_stdlib_path="$(XLS_DSLX_STDLIB)" \
	  --output_file=build/xls/rxm/raw.ir > build/xls/rxm/convert.log 2>&1
	$(XLS_RUN) "$(XLS_OPT)" build/xls/rxm/raw.ir \
	  --output_path=build/xls/rxm/opt.ir > build/xls/rxm/opt.log 2>&1
	$(XLS_RUN) "$(XLS_CODEGEN)" --generator=pipeline \
	  --pipeline_stages=$(XLS_PIPELINE_STAGES) \
	  --delay_model="$(XLS_DELAY_MODEL)" --module_name=nic_rx_mover_core \
	  --reset=rst_n --reset_active_low=true --reset_asynchronous=true \
	  --reset_data_path=true --streaming_channel_data_suffix=_data \
	  --streaming_channel_valid_suffix=_valid \
	  --streaming_channel_ready_suffix=_ready \
	  --output_verilog_path=rtl/xls/nic_rx_mover_core.sv \
	  build/xls/rxm/opt.ir > build/xls/rxm/codegen.log 2>&1
	-$(XLS_RUN) chown -R "$$(id -u):$$(id -g)" build/xls 2>/dev/null || true

bit-local: stage
	$(VIVADO) -mode batch -notrace -source syn/vivado/build_kria_bitstream.tcl
	@grep -E "URAM|Block RAM Tile" build/vivado/$(APP).utilization.rpt | head -6
	@grep -E "WNS|TNS|WHS" build/vivado/$(APP).timing.rpt | head -4

gen-local: stage
	sed -e '/^launch_runs/,$$d' \
		syn/vivado/build_kria_bitstream.tcl > build/gen_only.tcl
	printf '\ngenerate_target all [get_files [lindex [get_files *.bd] 0]]\nputs "GEN_ONLY_OK"\n' >> build/gen_only.tcl
	$(VIVADO) -mode batch -notrace -source build/gen_only.tcl

bit: stage
	@test -n "$(BUILD_HOST)" || { echo "BUILD_HOST is unset; pass BUILD_HOST=user@host or use 'make bit-local'"; exit 1; }
	rsync -a --delete rtl constraints syn $(BUILD_HOST):$(BUILD_DIR)/
	ssh $(BUILD_HOST) 'mkdir -p $(BUILD_DIR)/build'
	rsync -a --delete build/assets $(BUILD_HOST):$(BUILD_DIR)/build/
	ssh $(BUILD_HOST) 'cd $(BUILD_DIR) && \
		$(VIVADO) -mode batch -notrace -source syn/vivado/build_kria_bitstream.tcl'
	mkdir -p build/vivado
	rsync -a $(BUILD_HOST):$(BUILD_DIR)/build/vivado/$(APP).bit.bin build/vivado/
	rsync -a $(BUILD_HOST):$(BUILD_DIR)/build/vivado/$(APP).utilization.rpt build/vivado/
	rsync -a $(BUILD_HOST):$(BUILD_DIR)/build/vivado/$(APP).timing.rpt build/vivado/
	@grep -E "URAM|Block RAM Tile" build/vivado/$(APP).utilization.rpt | head -6
	@grep -E "WNS|TNS|WHS" build/vivado/$(APP).timing.rpt | head -4

# Block-design generation only (no synth/P&R): catches BD wiring errors in
# about a minute instead of a full build. gen_only.tcl is the build tcl
# truncated before launch_runs plus a generate_target trailer.
gen: stage
	@test -n "$(BUILD_HOST)" || { echo "BUILD_HOST is unset; pass BUILD_HOST=user@host or use 'make gen-local'"; exit 1; }
	rsync -a --delete rtl constraints syn $(BUILD_HOST):$(BUILD_DIR)/
	ssh $(BUILD_HOST) 'mkdir -p $(BUILD_DIR)/build'
	rsync -a --delete build/assets $(BUILD_HOST):$(BUILD_DIR)/build/
	sed -e 's|^set root .*|set root $(BUILD_DIR)|' -e '/^launch_runs/,$$d' \
		syn/vivado/build_kria_bitstream.tcl > build/gen_only.tcl
	printf '\ngenerate_target all [get_files [lindex [get_files *.bd] 0]]\nputs "GEN_ONLY_OK"\n' >> build/gen_only.tcl
	rsync -a build/gen_only.tcl $(BUILD_HOST):$(BUILD_DIR)/build/
	ssh $(BUILD_HOST) 'cd $(BUILD_DIR) && \
		$(VIVADO) -mode batch -notrace -source build/gen_only.tcl'

# Sim tests the same staged RTL the bitstream builds.
sim: stage
	$(PYTHON) sim/run_smoke.py

dtbo:
	mkdir -p build
	dtc -I dts -O dtb -o build/$(APP).dtbo dts/$(APP).dtsi

# One-click deployment of the prebuilt kit (no Vivado needed). Override
# KRIA_HOST=user@board and optionally KRIA_KEY=/path/to/key.
deploy-prebuilt:
	KRIA_KEY="$(KRIA_KEY)" ./prebuilt/deploy.sh $(KRIA_HOST)

# Stages the app on kria; the privileged steps (copy into
# /lib/firmware/xilinx, xmutil loadapp) need sudo on kria and are printed,
# not executed.
deploy: dtbo
	@test -f build/vivado/$(APP).bit.bin || \
		{ echo "build/vivado/$(APP).bit.bin missing; run 'make bit' or 'make bit-local' first"; exit 1; }
	$(KRIA) 'mkdir -p ~/firmware/$(APP)'
	printf '{\n    "shell_type" : "XRT_FLAT",\n    "num_slots": "1"\n}\n' > build/shell.json
	scp $(SSH_OPTS) build/vivado/$(APP).bit.bin \
		build/$(APP).dtbo build/shell.json $(KRIA_HOST):~/firmware/$(APP)/
	@printf '%s\n' 'Run on $(KRIA_HOST) (needs sudo):'
	@printf '  %s\n' \
		'sudo mkdir -p /lib/firmware/xilinx/$(APP)' \
		'sudo cp ~/firmware/$(APP)/$(APP).bit.bin ~/firmware/$(APP)/$(APP).dtbo ~/firmware/$(APP)/shell.json /lib/firmware/xilinx/$(APP)/' \
		'sudo xmutil loadapp $(APP)' \
		'sudo xmutil listapps'

clean:
	rm -rf build
