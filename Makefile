SHELL := /usr/bin/env bash
.DEFAULT_GOAL := help

.PHONY: help check-isolation gen-protocol check-protocol test test-wave0 build flash-akeman flash-arcade patch-tinygo

help: ## 显示可用目标
	@awk 'BEGIN {FS = ":.*## "} /^[a-zA-Z0-9_-]+:.*## / {printf "  %-18s %s\n", $$1, $$2}' $(MAKEFILE_LIST)

check-isolation: ## 独立工程隔离与锁定驱动 SHA-256 核验
	@./scripts/check-isolation.sh

gen-protocol: ## 由 pkg/protocol/schema.json 生成跨语言协议代码
	@python3 ./scripts/gen-protocol.py --generate

check-protocol: ## 校验生成文件与 pkg/protocol/schema.json 完全一致
	@python3 ./scripts/gen-protocol.py --check

test-wave0: ## 运行 Wave 0 核心包单测（含 -race）
	@go test -race -count=1 ./pkg/protocol ./pkg/textfmt ./firmware/driver/ps2 ./firmware/driver/i2cbus

test: ## 运行全栈门禁（若 scripts/test.sh 尚未落成则执行 Wave 0 门禁）
	@if [ -x ./scripts/test.sh ]; then ./scripts/test.sh; else $(MAKE) check-isolation check-protocol test-wave0; fi

build: ## 编译双车固件并校验 Flash/RAM 红线（Wave 1 提供 scripts/build.sh）
	@./scripts/build.sh

flash-akeman: ## 烧录 AkeMan 固件（Wave 1 提供 scripts/flash.sh）
	@./scripts/flash.sh akeman

flash-arcade: ## 烧录 Arcade 固件（Wave 1 提供 scripts/flash.sh）
	@./scripts/flash.sh arcade

patch-tinygo: ## 修补 TinyGo STM32F103 TIM4->TIM1 节拍（需 root 权限）
	@./scripts/patch-tinygo-f103-tick.sh
