#!/usr/bin/env python3
"""Run SIH fleet data collection with the Mac VMware guest's graphics settings."""

import os

from run_desktop_data_collection import main


if __name__ == "__main__":
    os.environ["SIH_NVIDIA_OFFLOAD"] = "0"
    main(mac_vm=True)
