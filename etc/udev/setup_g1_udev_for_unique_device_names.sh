#!/bin/bash
set -euo pipefail

if [[ $# -ne 2 && $# -ne 6 ]]; then
  printf 'Usage: %s <right_hand_kernels> <left_hand_kernels> [<right_idVendor> <right_idProduct> <left_idVendor> <left_idProduct>]\n' "$0" >&2
  printf 'USB IDs default to 1a86:7523 for both hands.\n' >&2
  printf 'Find these attributes with: udevadm info --name=/dev/ttyUSB0 --attribute-walk\n' >&2
  exit 1
fi
if [[ "$1" == "$2" ]]; then
  printf 'The right and left hands must use different USB device KERNELS.\n' >&2
  exit 1
fi

source "$(dirname "$(realpath "$0")")/../../inspire_hand_ros2/inspire_hand_driver/scripts/setup_inspire_udev.sh"
right_rule=$(inspire_udev_rule "$1" inspire_right "${3-1a86}" "${4-7523}")
left_rule=$(inspire_udev_rule "$2" inspire_left "${5-1a86}" "${6-7523}")
install_inspire_udev_rules 99-g1-inspire-unique-device-names.rules "$right_rule"$'\n'"$left_rule"
