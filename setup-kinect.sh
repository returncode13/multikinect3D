#!/bin/bash
# Setup script to unbind Kinect from kernel driver and set permissions

set -e

echo "Setting up Kinect Xbox 360..."

# Find Kinect USB devices
KINECT_CAMERA=$(lsusb | grep "045e:02ae" | awk '{print $2 "-" $4}' | tr -d ':')
KINECT_MOTOR=$(lsusb | grep "045e:02b0" | awk '{print $2 "-" $4}' | tr -d ':')
KINECT_AUDIO=$(lsusb | grep "045e:02ad" | awk '{print $2 "-" $4}' | tr -d ':')

echo "Found Kinect devices:"
echo "  Camera: $KINECT_CAMERA"
echo "  Motor: $KINECT_MOTOR"
echo "  Audio: $KINECT_AUDIO"

# Function to unbind device from kernel driver
unbind_device() {
    local busdev=$1
    local bus=$(echo $busdev | cut -d'-' -f1)
    local dev=$(echo $busdev | cut -d'-' -f2)

    # Find the USB path
    for path in /sys/bus/usb/devices/*; do
        if [ -f "$path/busnum" ] && [ -f "$path/devnum" ]; then
            local b=$(cat "$path/busnum")
            local d=$(cat "$path/devnum")
            if [ "$b" = "$((10#$bus))" ] && [ "$d" = "$((10#$dev))" ]; then
                local devpath=$(basename "$path")
                echo "Unbinding $devpath..."

                # Check for bound interfaces
                for iface in "$path"/*:*; do
                    if [ -d "$iface" ] && [ -f "$iface/driver/unbind" ]; then
                        local ifacename=$(basename "$iface")
                        echo "  Unbinding interface $ifacename"
                        echo "$ifacename" | sudo tee "$iface/driver/unbind" > /dev/null 2>&1 || true
                    fi
                done
                break
            fi
        fi
    done
}

# Unbind all Kinect devices
for dev in "$KINECT_CAMERA" "$KINECT_MOTOR" "$KINECT_AUDIO"; do
    if [ -n "$dev" ]; then
        unbind_device "$dev"
    fi
done

# Set permissions on USB devices
echo "Setting USB device permissions..."
for dev in /dev/bus/usb/001/*; do
    sudo chmod 666 "$dev" 2>/dev/null || true
done

echo "Done! You can now run: docker compose run --rm kinect"
