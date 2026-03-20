#!/usr/bin/env python3

import subprocess

RED = '\033[91m'
GREEN = '\033[92m'

def check_usb_devices(device_names,device_ids):
    output = subprocess.run(["lsusb"], stdout=subprocess.PIPE)
    output_text = output.stdout.decode('utf-8')  # Decode bytes to string

    connected_devices = []

    for device_name,device_id in zip(device_names,device_ids):
        if device_id in output_text:
            print(f"\033[92m{device_name} is connected.\033[0m")
            # Add more checks here as needed
            connected_devices.append(device_id)
        else:
            print(f"\033[91m{device_name} is not connected.\033[0m")

    return connected_devices

def check_ethernet_connection(names,ip_addresses, ports):
    connected_ips = []
    for name,ip_address, port in zip(names,ip_addresses, ports):
        result = subprocess.run(["nc", "-z", "-v", "-w5", ip_address, port], stdout=subprocess.PIPE, stderr=subprocess.PIPE)
        result_stdout = result.stdout.decode('utf-8')  # Decode stdout to string
        result_stderr = result.stderr.decode('utf-8')  # Decode stderr to string

        status = "connected" if "succeeded" in result_stderr else "not connected"
        if status == "connected":
            print(f"\033[92mEthernet connection to {name} is {status}.\033[0m")
        else:
            print(f"\033[91mEthernet connection to {name} is {status}.\033[0m")
        if "succeeded" in result_stderr:
            connected_ips.append(ip_address)
    return connected_ips

usb_device_names = ["Gripper", "RoboClaw", "Camera"]
usb_device_ids = ["2f5d:2202", "2341:0042", "8086:0b07"]

# List of IP addresses to check for Ethernet connectivity
ethernet_names = ["Rear_Lidar","Front_Lidar","Jetson"]
ethernet_ips = ["192.168.1.47", "192.168.1.20", "192.168.1.122"]
ethernet_ports = ['2112', '2112', '22']

check_usb_devices(usb_device_names,usb_device_ids)
check_ethernet_connection(ethernet_names,ethernet_ips, ethernet_ports)

