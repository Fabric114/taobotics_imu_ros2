#!/bin/bash

sudo cp ./usb_rules/serial.rules /etc/udev/rules.d/
sudo udevadm control --reload-rules
sudo udevadm trigger --action=add
sudo service udev reload
sudo service udev restart
sudo systemctl daemon-reload

#!/bin/bash
# ==========================================================
# Setup serial port access for current user (ROS, Arduino, etc.)
# Works even if /dev/ttyUSB0 is not connected yet
# ==========================================================

USER_NAME=$(whoami)
GROUP="dialout"

echo "----------------------------------------"
echo " Serial Port Permission Setup"
echo "----------------------------------------"

# Check if user already in dialout group
if groups "$USER_NAME" | grep -q "\b$GROUP\b"; then
    echo "✅ User '$USER_NAME' is already in group '$GROUP'."
else
    echo "�️  Adding user '$USER_NAME' to group '$GROUP'..."
    sudo usermod -a -G "$GROUP" "$USER_NAME"
    echo "✅ User added to '$GROUP'. You must log out and log back in for it to take effect."
fi

echo ""
read -p "Do you want to create a udev rule for all /dev/ttyUSB* devices? (y/n): " CREATE_RULE

if [[ "$CREATE_RULE" =~ ^[Yy]$ ]]; then
    echo "� Creating udev rule to set permissions automatically..."

    # Create udev rules file
    RULE_FILE="/etc/udev/rules.d/99-usb-serial.rules"
    sudo bash -c "cat > $RULE_FILE" <<EOF
# Allow all users in 'dialout' to access USB serial devices
KERNEL=="ttyUSB[0-9]*", MODE="0666", GROUP="dialout"
EOF

    echo "✅ Udev rule created at $RULE_FILE"
    echo "� Reloading udev rules..."
    sudo udevadm control --reload-rules && sudo udevadm trigger
    echo "✅ Udev rules reloaded."
else
    echo "⏩ Skipping udev rule creation."
fi

echo ""
echo "� Done!"
echo "If you were just added to 'dialout', please log out and log back in before using serial devices."
