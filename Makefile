MODULE_NAME := aos-mpu6050
KERNEL_DIR  ?= /lib/modules/$(shell uname -r)/build
PWD         := $(shell pwd)

obj-m            := $(MODULE_NAME).o
$(MODULE_NAME)-y := aos_mpu6050_core.o aos_mpu6050_ring.o aos_mpu6050_trigger.o

.PHONY: all clean install remove reload \
         test-accel test-gyro test-accel-temp test-gyro-temp test-all test-read

all:
	$(MAKE) -C $(KERNEL_DIR) M=$(PWD) modules

clean:
	$(MAKE) -C $(KERNEL_DIR) M=$(PWD) clean

install:
	sudo modprobe industrialio
	sudo modprobe industrialio-triggered-buffer
	sudo insmod $(MODULE_NAME).ko

remove:
	@for dev in /sys/bus/i2c/drivers/$(MODULE_NAME)/[0-9]*-[0-9]*; do \
		[ -e "$$dev" ] || continue; \
		echo "Unbinding $$(basename $$dev)"; \
		echo $$(basename $$dev) | sudo tee /sys/bus/i2c/drivers/$(MODULE_NAME)/unbind > /dev/null; \
	done
	-sudo rmmod $(MODULE_NAME)

reload: remove all install

# ============================================================================
# Sysfs-driven scan-mask recipes
# ============================================================================

SYSFS := /sys/bus/iio/devices/iio:device0
SCAN  := $(SYSFS)/scan_elements

_reset:
	@sudo bash -c 'echo 0 > $(SYSFS)/buffer0/enable' 2>/dev/null || true
	@sleep 0.1
	@for s in in_accel_x_en in_accel_y_en in_accel_z_en in_temp_en in_anglvel_x_en in_anglvel_y_en in_anglvel_z_en in_timestamp_en; do \
		sudo bash -c "echo 0 > $(SCAN)/$$s" 2>/dev/null || true; \
	done
	@sleep 0.2

_enable:
	@sudo bash -c 'echo 64 > $(SYSFS)/buffer0/length'
	@sudo bash -c 'echo 1 > $(SYSFS)/buffer0/enable'

test-accel: _reset
	@echo "=== ACCELEROMETER ONLY ==="
	@sudo bash -c 'echo 1 > $(SCAN)/in_accel_x_en && echo 1 > $(SCAN)/in_accel_y_en && echo 1 > $(SCAN)/in_accel_z_en && echo 1 > $(SCAN)/in_timestamp_en'
	@$(MAKE) _enable

test-gyro: _reset
	@echo "=== GYROSCOPE ONLY ==="
	@sudo bash -c 'echo 1 > $(SCAN)/in_anglvel_x_en && echo 1 > $(SCAN)/in_anglvel_y_en && echo 1 > $(SCAN)/in_anglvel_z_en && echo 1 > $(SCAN)/in_timestamp_en'
	@$(MAKE) _enable

test-accel-temp: _reset
	@echo "=== ACCELEROMETER + TEMPERATURE ==="
	@sudo bash -c 'echo 1 > $(SCAN)/in_accel_x_en && echo 1 > $(SCAN)/in_accel_y_en && echo 1 > $(SCAN)/in_accel_z_en && echo 1 > $(SCAN)/in_temp_en && echo 1 > $(SCAN)/in_timestamp_en'
	@$(MAKE) _enable

test-gyro-temp: _reset
	@echo "=== GYROSCOPE + TEMPERATURE ==="
	@sudo bash -c 'echo 1 > $(SCAN)/in_anglvel_x_en && echo 1 > $(SCAN)/in_anglvel_y_en && echo 1 > $(SCAN)/in_anglvel_z_en && echo 1 > $(SCAN)/in_temp_en && echo 1 > $(SCAN)/in_timestamp_en'
	@$(MAKE) _enable

test-all: _reset
	@echo "=== ALL SENSORS ==="
	@sudo bash -c 'echo 1 > $(SCAN)/in_accel_x_en && echo 1 > $(SCAN)/in_accel_y_en && echo 1 > $(SCAN)/in_accel_z_en && echo 1 > $(SCAN)/in_temp_en && echo 1 > $(SCAN)/in_anglvel_x_en && echo 1 > $(SCAN)/in_anglvel_y_en && echo 1 > $(SCAN)/in_anglvel_z_en && echo 1 > $(SCAN)/in_timestamp_en'
	@$(MAKE) _enable

test-read:
	@echo "Reading sensor data (CTRL+C to stop)..."
	@sudo python3 -u read_mpu6050.py
