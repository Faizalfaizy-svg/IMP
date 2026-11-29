#!/bin/bash
# =====================================================================
#  setup.sh  -  run ONCE on the Raspberry Pi 4:   bash setup.sh
#  Installs the libraries and turns on I2C, SPI and the USB/serial.
# =====================================================================
set -e

echo "== Installing libraries =="
sudo apt update
sudo apt install -y python3-lgpio python3-flask python3-serial python3-spidev \
                    python3-opencv python3-numpy python3-picamera2 python3-matplotlib \
                    imx500-all
pip3 install --break-system-packages smbus2

echo "== Turning on I2C and SPI =="
sudo raspi-config nonint do_i2c 0
sudo raspi-config nonint do_spi 0

echo "== Adding user to hardware groups =="
sudo usermod -aG gpio,i2c,spi,dialout,video "$USER"

echo ""
echo "Done. Now restart the Pi:   sudo reboot"
