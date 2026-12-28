#!/bin/bash
cd "$(dirname "$0")"

echo "=== SYSTEM INFO ==="
which python3
python3 --version

echo ""
echo "=== CREATING VENV ==="
python3 -m venv venv

echo ""
echo "=== INSTALLING PACKAGES ==="
./venv/bin/python3 -m pip install --upgrade pip
./venv/bin/python3 -m pip install matplotlib keyboard pyserial openpyxl

echo ""
echo "=== RUNNING TESTBENCH ==="
./venv/bin/python3 science_testbench.py

read -p "Press Enter to close..."