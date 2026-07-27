#!/bin/bash

set -e  # Exit on error

# Get the directory where this script is located
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
ORIGINAL_DIR="$(pwd)"

echo "=========================================="
echo "IgH EtherCAT Master Installation Script"
echo "=========================================="

# Function to check and install build dependencies
check_build_dependencies() {
    echo ""
    echo "Checking build dependencies..."
    echo "----------------------------------------"
    
    # Detect package manager
    if command -v apt-get >/dev/null 2>&1; then
        PKG_MANAGER="apt-get"
        UPDATE_CMD="sudo apt-get update"
        INSTALL_CMD="sudo apt-get install -y"
    elif command -v yum >/dev/null 2>&1; then
        PKG_MANAGER="yum"
        UPDATE_CMD="sudo yum check-update || true"
        INSTALL_CMD="sudo yum install -y"
    elif command -v dnf >/dev/null 2>&1; then
        PKG_MANAGER="dnf"
        UPDATE_CMD="sudo dnf check-update || true"
        INSTALL_CMD="sudo dnf install -y"
    else
        echo "Warning: Could not detect package manager. Please install build dependencies manually."
        echo "Required packages: build-essential, autoconf, automake, libtool, pkg-config, linux-headers"
        return 1
    fi
    
    # Required packages for building IgH EtherCAT Master
    REQUIRED_PACKAGES=()
    
    if [ "$PKG_MANAGER" = "apt-get" ]; then
        REQUIRED_PACKAGES=(
            "build-essential"
            "autoconf"
            "automake"
            "libtool"
            "pkg-config"
            "linux-headers-$(uname -r)"
            "git"
        )
    elif [ "$PKG_MANAGER" = "yum" ] || [ "$PKG_MANAGER" = "dnf" ]; then
        REQUIRED_PACKAGES=(
            "gcc"
            "gcc-c++"
            "make"
            "autoconf"
            "automake"
            "libtool"
            "pkgconfig"
            "kernel-devel"
            "git"
        )
    fi
    
    # Check which packages are missing
    MISSING_PACKAGES=()
    
    for pkg in "${REQUIRED_PACKAGES[@]}"; do
        if [ "$PKG_MANAGER" = "apt-get" ]; then
            if ! dpkg -l | grep -q "^ii.*$pkg"; then
                MISSING_PACKAGES+=("$pkg")
            fi
        elif [ "$PKG_MANAGER" = "yum" ] || [ "$PKG_MANAGER" = "dnf" ]; then
            if ! rpm -q "$pkg" >/dev/null 2>&1; then
                MISSING_PACKAGES+=("$pkg")
            fi
        fi
    done
    
    if [ ${#MISSING_PACKAGES[@]} -eq 0 ]; then
        echo "All required build dependencies are installed."
        return 0
    fi
    
    echo "Missing build dependencies: ${MISSING_PACKAGES[*]}"
    
    # Prompt user to install
    if [ -t 0 ]; then
        read -p "Do you want to install missing dependencies? (y/n) [default: y] " -n 1 -r
        echo
        if [[ ! $REPLY =~ ^[Nn]$ ]]; then
            echo "Installing missing dependencies..."
            $UPDATE_CMD
            $INSTALL_CMD "${MISSING_PACKAGES[@]}"
            echo "Build dependencies installed successfully."
            return 0
        else
            echo "Skipping dependency installation. Build may fail."
            return 1
        fi
    else
        # Non-interactive mode - install automatically
        echo "Running non-interactively. Installing missing dependencies..."
        $UPDATE_CMD
        $INSTALL_CMD "${MISSING_PACKAGES[@]}"
        echo "Build dependencies installed successfully."
        return 0
    fi
}

# Step 0: Check build dependencies
check_build_dependencies || echo "Warning: Some dependencies may be missing. Build may fail."

# Step 1: Install IgH EtherCAT Master
echo ""
echo "Step 1: Installing IgH EtherCAT Master..."
echo "----------------------------------------"

# Check if EtherCAT is already installed
ETHERCAT_INSTALLED=false
if command -v ethercat >/dev/null 2>&1 || systemctl list-unit-files | grep -q "^ethercat"; then
    ETHERCAT_INSTALLED=true
fi

# Prompt user if EtherCAT appears to be installed
REBUILD_ETHERCAT=true
if [ "$ETHERCAT_INSTALLED" = true ]; then
    echo "EtherCAT appears to be already installed."
    if [ -t 0 ]; then
        read -p "Do you want to rebuild and reinstall EtherCAT? (y/n) [default: n] " -n 1 -r
        echo
        if [[ ! $REPLY =~ ^[Yy]$ ]]; then
            REBUILD_ETHERCAT=false
            echo "Skipping EtherCAT rebuild and installation."
        else
            echo "Proceeding with EtherCAT rebuild and installation."
        fi
    else
        echo "Running non-interactively. Skipping EtherCAT rebuild."
        REBUILD_ETHERCAT=false
    fi
fi

# Build and install EtherCAT if requested
if [ "$REBUILD_ETHERCAT" = true ]; then
    # Navigate to script directory for ethercat clone
    cd "$SCRIPT_DIR"

    # Check if ethercat directory already exists
    if [ -d "ethercat" ]; then
        echo "ethercat directory already exists. Skipping clone..."
        cd ethercat
    else
        echo "Cloning stable-1.6 branch..."
        git clone -b stable-1.6 https://gitlab.com/etherlab.org/ethercat.git
        cd ethercat
    fi

    # Bootstrap if needed
    if [ ! -f "configure" ]; then
        echo "Running bootstrap..."
        ./bootstrap
    fi

    # Detect Linux kernel headers directory
    KERNEL_VERSION=$(uname -r)
    LINUX_DIR=""
    
    # Function to check if a directory is a valid kernel source
    is_valid_kernel_source() {
        local dir="$1"
        if [ ! -d "$dir" ] || [ ! -f "$dir/.config" ]; then
            return 1
        fi
        # Check if it has the standard include structure or nested kernel source
        if [ -f "$dir/include/config/kernel.release" ] || \
           [ -f "$dir/.kernelrelease" ] || \
           [ -f "$dir/include/linux/utsrelease.h" ] || \
           [ -f "$dir/include/generated/utsrelease.h" ] || \
           [ -d "$dir/3rdparty/canonical/linux-jammy/kernel-source" ]; then
            return 0
        fi
        return 1
    }
    
    # For RT kernels, prioritize checking the source symlink first
    if [[ "$KERNEL_VERSION" == *"-rt-"* ]] && [ -L "/lib/modules/${KERNEL_VERSION}/source" ]; then
        SYMLINK_TARGET=$(readlink -f "/lib/modules/${KERNEL_VERSION}/source" 2>/dev/null)
        if [ -n "$SYMLINK_TARGET" ] && is_valid_kernel_source "$SYMLINK_TARGET"; then
            LINUX_DIR="$SYMLINK_TARGET"
        fi
    fi
    
    # Try common locations for kernel headers (if not already found)
    if [ -z "$LINUX_DIR" ]; then
        POSSIBLE_DIRS=(
            "/lib/modules/${KERNEL_VERSION}/build"
            "/lib/modules/${KERNEL_VERSION}/source"
            "/usr/src/linux-headers-${KERNEL_VERSION}"
            "/usr/src/linux-headers-$(echo ${KERNEL_VERSION} | sed 's/-rt-tegra/-tegra-ubuntu22.04_aarch64/')"
        )
        
        for dir in "${POSSIBLE_DIRS[@]}"; do
            # If it's a symlink, follow it
            if [ -L "$dir" ]; then
                REAL_DIR=$(readlink -f "$dir" 2>/dev/null)
                if [ -n "$REAL_DIR" ] && is_valid_kernel_source "$REAL_DIR"; then
                    LINUX_DIR="$REAL_DIR"
                    break
                fi
            elif is_valid_kernel_source "$dir"; then
                LINUX_DIR="$dir"
                break
            fi
        done
    fi
    
    # If still not found, try to find RT kernel source in jetson_kernel directory
    if [ -z "$LINUX_DIR" ] && [[ "$KERNEL_VERSION" == *"-rt-"* ]]; then
        # Look for kernel source in jetson_kernel workspace
        JETSON_KERNEL_PATHS=(
            "${SCRIPT_DIR}/../../../../jetson_kernel/Linux_for_Tegra/source/kernel/kernel-jammy-src"
            "${ORIGINAL_DIR}/jetson_kernel/Linux_for_Tegra/source/kernel/kernel-jammy-src"
            "$HOME/Workspace/featheros/jetson_kernel/Linux_for_Tegra/source/kernel/kernel-jammy-src"
            "/home/*/Workspace/featheros/jetson_kernel/Linux_for_Tegra/source/kernel/kernel-jammy-src"
        )
        for path in "${JETSON_KERNEL_PATHS[@]}"; do
            # Expand glob patterns
            for expanded_path in $path; do
                if [ -d "$expanded_path" ] && is_valid_kernel_source "$expanded_path"; then
                    LINUX_DIR="$expanded_path"
                    break 2
                fi
            done
        done
    fi
    
    # If still not found, try to find any linux-headers directory matching the kernel version
    if [ -z "$LINUX_DIR" ]; then
        FOUND_DIR=$(find /usr/src -maxdepth 1 -type d -name "linux-headers*${KERNEL_VERSION%%-rt-tegra}*" 2>/dev/null | head -1)
        if [ -n "$FOUND_DIR" ] && is_valid_kernel_source "$FOUND_DIR"; then
            LINUX_DIR="$FOUND_DIR"
        fi
    fi
    
    # If still not found, try the symlink
    if [ -z "$LINUX_DIR" ]; then
        SYMLINK="/usr/src/linux-headers-${KERNEL_VERSION}"
        if [ -L "$SYMLINK" ]; then
            REAL_DIR=$(readlink -f "$SYMLINK")
            if is_valid_kernel_source "$REAL_DIR"; then
                LINUX_DIR="$REAL_DIR"
            fi
        fi
    fi
    
    # Check for nested kernel source (Jetson/NVIDIA structure)
    if [ -n "$LINUX_DIR" ] && [ -d "$LINUX_DIR/3rdparty/canonical/linux-jammy/kernel-source" ]; then
        NESTED_SOURCE="$LINUX_DIR/3rdparty/canonical/linux-jammy/kernel-source"
        if [ -f "$NESTED_SOURCE/.config" ] && \
           ([ -f "$NESTED_SOURCE/include/config/kernel.release" ] || \
            [ -f "$NESTED_SOURCE/include/generated/utsrelease.h" ] || \
            [ -f "$NESTED_SOURCE/include/linux/utsrelease.h" ]); then
            LINUX_DIR="$NESTED_SOURCE"
        fi
    fi
    
    if [ -z "$LINUX_DIR" ]; then
        echo "Error: Could not find Linux kernel headers directory."
        echo "Searched in: ${POSSIBLE_DIRS[*]}"
        echo ""
        if [[ "$KERNEL_VERSION" == *"-rt-"* ]]; then
            echo "For RT kernels, the source is typically in:"
            echo "  ~/Workspace/featheros/jetson_kernel/Linux_for_Tegra/source/kernel/kernel-jammy-src"
            echo ""
            echo "Or check: ls -la /lib/modules/${KERNEL_VERSION}/source"
            echo ""
        fi
        echo "Please install kernel headers or provide the kernel source directory."
        exit 1
    fi
    
    echo "Found Linux kernel headers at: $LINUX_DIR"
    
    # Fix kernel source CONFIG_LOCALVERSION if it doesn't match running kernel
    # This ensures modules get the correct vermagic
    if [[ "$KERNEL_VERSION" == *"-rt-tegra"* ]] && [ -f "$LINUX_DIR/.config" ]; then
        EXPECTED_LOCALVERSION="-rt-tegra"
        CURRENT_LOCALVERSION=$(grep "^CONFIG_LOCALVERSION=" "$LINUX_DIR/.config" 2>/dev/null | cut -d'"' -f2 || echo "")
        if [ "$CURRENT_LOCALVERSION" != "$EXPECTED_LOCALVERSION" ]; then
            echo "Fixing kernel source CONFIG_LOCALVERSION to match running kernel..."
            sed -i "s|^CONFIG_LOCALVERSION=.*|CONFIG_LOCALVERSION=\"$EXPECTED_LOCALVERSION\"|" "$LINUX_DIR/.config"
            # Regenerate kernel version headers
            cd "$LINUX_DIR"
            make prepare >/dev/null 2>&1 || true
            cd - > /dev/null
            echo "Kernel source version updated to match running kernel."
        fi
    fi
    
    # Check and rebuild kernel build tools if they're in wrong architecture
    # (e.g., if kernel was cross-compiled on x86_64 but we're building on ARM64)
    NEEDS_REBUILD=false
    if [ -f "$LINUX_DIR/scripts/basic/fixdep" ]; then
        FIXDEP_ARCH=$(file "$LINUX_DIR/scripts/basic/fixdep" 2>/dev/null | grep -oE "(x86-64|ARM|aarch64)" || echo "")
        if [[ "$FIXDEP_ARCH" == "x86-64" ]]; then
            NEEDS_REBUILD=true
        fi
    fi
    # Also check modpost which is needed for module building
    if [ -f "$LINUX_DIR/scripts/mod/modpost" ]; then
        MODPOST_ARCH=$(file "$LINUX_DIR/scripts/mod/modpost" 2>/dev/null | grep -oE "(x86-64|ARM|aarch64)" || echo "")
        if [[ "$MODPOST_ARCH" == "x86-64" ]]; then
            NEEDS_REBUILD=true
        fi
    fi
    
        if [ "$NEEDS_REBUILD" = true ]; then
        echo "Rebuilding kernel build tools for native architecture..."
        cd "$LINUX_DIR"
        # Clean and rebuild all host tools (scripts, mod tools, etc.)
        rm -f scripts/basic/fixdep scripts/kconfig/conf scripts/kconfig/mconf scripts/dtc/dtc 2>/dev/null
        rm -f scripts/mod/modpost scripts/mod/modpost.o scripts/mod/*.o 2>/dev/null
        rm -rf scripts/dtc/*.o scripts/kconfig/*.o 2>/dev/null
        # Rebuild all scripts tools including modpost
        # Use 'prepare scripts' to ensure all tools are built
        make HOSTCC=gcc HOSTCXX=g++ prepare scripts 2>&1 | grep -E "(HOSTCC|HOSTLD|modpost|Error|error)" | tail -10 || true
        cd - > /dev/null
        echo "Kernel build tools rebuilt."
    fi
    
    # Verify kernel version matches running kernel
    SOURCE_KERNEL_VERSION=""
    if [ -f "$LINUX_DIR/include/generated/utsrelease.h" ]; then
        SOURCE_KERNEL_VERSION=$(grep -oP 'UTS_RELEASE "\K[^"]+' "$LINUX_DIR/include/generated/utsrelease.h" 2>/dev/null || echo "")
    elif [ -f "$LINUX_DIR/include/config/kernel.release" ]; then
        SOURCE_KERNEL_VERSION=$(cat "$LINUX_DIR/include/config/kernel.release" 2>/dev/null || echo "")
    elif [ -f "$LINUX_DIR/.kernelrelease" ]; then
        SOURCE_KERNEL_VERSION=$(cat "$LINUX_DIR/.kernelrelease" 2>/dev/null || echo "")
    fi
    
    if [ -n "$SOURCE_KERNEL_VERSION" ] && [ "$SOURCE_KERNEL_VERSION" != "$KERNEL_VERSION" ]; then
        echo "Warning: Kernel source version ($SOURCE_KERNEL_VERSION) does not match running kernel ($KERNEL_VERSION)"
        echo "This may cause 'Exec format error' when loading modules."
        echo "Modules built against $SOURCE_KERNEL_VERSION may not work with $KERNEL_VERSION"
        
        # Check if it's an RT vs non-RT mismatch
        if [[ "$KERNEL_VERSION" == *"-rt-"* ]] && [[ "$SOURCE_KERNEL_VERSION" != *"-rt-"* ]]; then
            echo "ERROR: Running RT kernel ($KERNEL_VERSION) but building against non-RT source ($SOURCE_KERNEL_VERSION)"
            echo ""
            echo "To fix this, you need the RT kernel source. Options:"
            echo ""
            echo "1. Find the RT kernel source:"
            echo "   The kernel source should be at:"
            echo "   ~/Workspace/featheros/jetson_kernel/Linux_for_Tegra/source/kernel/kernel-jammy-src"
            echo "   or check the symlink: ls -la /lib/modules/${KERNEL_VERSION}/source"
            echo ""
            echo "2. If the source exists elsewhere, create a symlink:"
            echo "   sudo ln -s /path/to/kernel-source /lib/modules/${KERNEL_VERSION}/source"
            echo ""
            echo "3. If you built the kernel, the source should be in your jetson_kernel directory."
            echo "   Check: find ~/Workspace/featheros/jetson_kernel -name 'kernel-jammy-src' -type d"
            echo ""
            echo "4. If the source doesn't exist, you may need to rebuild the kernel or"
            echo "   copy it from where it was originally built."
            exit 1
        elif [[ "$SOURCE_KERNEL_VERSION" == *"-rt-"* ]] && [[ "$KERNEL_VERSION" != *"-rt-"* ]]; then
            echo "Warning: Building against RT source but running non-RT kernel. This may work but is not recommended."
        fi
    fi

    # Configure
    echo "Configuring..."
    ./configure --sysconfdir=/etc --with-linux-dir="$LINUX_DIR"

    # Build
    echo "Building..."
    make all modules

    # Install
    echo "Installing..."
    sudo make modules_install install
    
    # Fix kernel version mismatch: modules may be installed to a different kernel version directory
    # than the running kernel (e.g., 5.15.148-tegra vs 5.15.148-rt-tegra)
    RUNNING_KERNEL=$(uname -r)
    
    # Find where modules were actually installed by checking recent ethercat directories
    for KERNEL_DIR in /lib/modules/*/; do
        if [ -d "${KERNEL_DIR}ethercat" ]; then
            INSTALLED_KERNEL=$(basename "$KERNEL_DIR")
            if [ "$INSTALLED_KERNEL" != "$RUNNING_KERNEL" ]; then
                echo "Fixing kernel version mismatch: modules installed to $INSTALLED_KERNEL, but running kernel is $RUNNING_KERNEL"
                if [ ! -d "/lib/modules/$RUNNING_KERNEL/ethercat" ]; then
                    sudo cp -r "${KERNEL_DIR}ethercat" "/lib/modules/$RUNNING_KERNEL/"
                    echo "Copied EtherCAT modules to /lib/modules/$RUNNING_KERNEL/ethercat"
                fi
                break
            fi
        fi
    done
    
    sudo depmod -a

    cd ..
else
    echo "Using existing EtherCAT installation."
fi

# Step 2: Detect Ethernet interfaces
echo ""
echo "Step 2: Detecting Ethernet interfaces..."
echo "----------------------------------------"

# Try to get Ethernet interfaces using ip link (preferred) or ifconfig
if command -v ip >/dev/null 2>&1; then
    # Use ip link to get physical Ethernet interfaces (exclude loopback, virtual, etc.)
    INTERFACES=($(ip link show | grep -E '^[0-9]+: (en|eth)' | grep -v '@' | awk '{print $2}' | sed 's/:$//'))
else
    # Fallback to ifconfig
    INTERFACES=($(ifconfig -a | grep -E '^[a-zA-Z0-9]+:' | grep -E '^(en|eth)' | awk -F: '{print $1}' | grep -v 'lo'))
fi

if [ ${#INTERFACES[@]} -eq 0 ]; then
    echo "Error: No Ethernet interfaces found!"
    echo "Available interfaces:"
    if command -v ip >/dev/null 2>&1; then
        ip link show
    else
        ifconfig -a
    fi
    exit 1
fi

echo "Found ${#INTERFACES[@]} Ethernet interface(s):"
for i in "${!INTERFACES[@]}"; do
    echo "  [$i] ${INTERFACES[$i]}"
done

# Select interfaces for master0 and master1
MASTER0_DEVICE="${INTERFACES[0]}"
MASTER1_DEVICE=""

if [ ${#INTERFACES[@]} -ge 2 ]; then
    MASTER1_DEVICE="${INTERFACES[1]}"
    echo ""
    echo "Using:"
    echo "  MASTER0_DEVICE: $MASTER0_DEVICE"
    echo "  MASTER1_DEVICE: $MASTER1_DEVICE"
elif [ ${#INTERFACES[@]} -eq 1 ]; then
    echo ""
    echo "Only one interface found. Using:"
    echo "  MASTER0_DEVICE: $MASTER0_DEVICE"
    echo "  MASTER1_DEVICE: (not configured)"
fi

# Step 3: Configure /etc/ethercat.conf
echo ""
echo "Step 3: Configuring /etc/ethercat.conf..."
echo "----------------------------------------"

# Check if ethercat.conf exists, if not create it
if [ ! -f "/etc/ethercat.conf" ]; then
    echo "Creating /etc/ethercat.conf..."
    sudo touch /etc/ethercat.conf
fi

# Backup existing configuration
if [ -f "/etc/ethercat.conf" ]; then
    sudo cp /etc/ethercat.conf /etc/ethercat.conf.bak
    echo "Backed up existing configuration to /etc/ethercat.conf.bak"
fi

# Create temporary config file
TMP_CONF=$(mktemp)

# Read existing config and remove old MASTER and DEVICE_MODULES lines
if [ -f "/etc/ethercat.conf" ]; then
    grep -v -E '^(MASTER[0-9]+_DEVICE|DEVICE_MODULES)=' /etc/ethercat.conf > "$TMP_CONF" || true
fi

# Add new configuration
{
    echo "# EtherCAT Master Configuration"
    echo "# Auto-generated by ethercat_setup.sh"
    echo ""
    echo "MASTER0_DEVICE=\"$MASTER0_DEVICE\""
    if [ -n "$MASTER1_DEVICE" ]; then
        echo "MASTER1_DEVICE=\"$MASTER1_DEVICE\""
    fi
    echo "DEVICE_MODULES=\"generic\""
} >> "$TMP_CONF"

# Install the new configuration
sudo cp "$TMP_CONF" /etc/ethercat.conf
rm "$TMP_CONF"

echo "Configuration written to /etc/ethercat.conf:"
echo "----------------------------------------"
sudo cat /etc/ethercat.conf
echo "----------------------------------------"

# Step 4: Enable and start EtherCAT service
echo ""
echo "Step 4: Enabling EtherCAT service..."
echo "----------------------------------------"

# Enable ethercat on boot
sudo systemctl enable ethercat || echo "Warning: Could not enable ethercat service (may not exist yet)"

# Start ethercat now
sudo systemctl start ethercat || echo "Warning: Could not start ethercat service (may need manual start)"

# Set up persistent permissions for EtherCAT device files using udev
echo ""
echo "Setting up persistent permissions for EtherCAT device files..."
UDEV_RULE_FILE="/etc/udev/rules.d/99-ethercat-permissions.rules"

# Check if rule already exists
if [ -f "$UDEV_RULE_FILE" ]; then
    echo "Backing up existing udev rule..."
    sudo cp "$UDEV_RULE_FILE" "${UDEV_RULE_FILE}.bak"
fi

# Create udev rule to set permissions on EtherCAT devices
sudo tee "$UDEV_RULE_FILE" > /dev/null <<EOF
# EtherCAT device permissions
# Automatically sets permissions to 666 (read/write for all) when devices are created
KERNEL=="EtherCAT[0-9]*", MODE="0666"
EOF

echo "Udev rule created at $UDEV_RULE_FILE"

# Reload udev rules
echo "Reloading udev rules..."
sudo udevadm control --reload-rules
sudo udevadm trigger

# Apply permissions to existing devices (if any)
if [ -e "/dev/EtherCAT0" ]; then
    sudo chmod 666 /dev/EtherCAT0
    echo "Applied permissions to existing /dev/EtherCAT0"
fi

if [ -e "/dev/EtherCAT1" ]; then
    sudo chmod 666 /dev/EtherCAT1
    echo "Applied permissions to existing /dev/EtherCAT1"
fi

echo "Permissions will now be set automatically whenever EtherCAT devices are created."

# Step 5: Build RH56F1 library
echo ""
echo "Step 5: Building RH56F1 library..."
echo "----------------------------------------"

# Navigate to the script directory (where the Makefile is)
cd "$SCRIPT_DIR"

if [ ! -f "Makefile" ]; then
    echo "Error: Makefile not found in $SCRIPT_DIR"
    exit 1
fi

if [ ! -f "rh56f1_wrapper.cpp" ] || [ ! -f "rh56f1_wrapper.h" ]; then
    echo "Error: Required source files (rh56f1_wrapper.cpp, rh56f1_wrapper.h) not found"
    exit 1
fi

echo "Building librh56f1.so..."
make clean || true  # Clean previous build (ignore errors if nothing to clean)
make

if [ -f "librh56f1.so" ]; then
    echo "Successfully built librh56f1.so"
    ls -lh librh56f1.so
else
    echo "Error: Build failed - librh56f1.so not found"
    exit 1
fi

# Return to original directory
cd "$ORIGINAL_DIR"

echo ""
echo "=========================================="
echo "Installation complete!"
echo "=========================================="
echo ""
echo "Next steps:"
echo "  1. Verify configuration: sudo cat /etc/ethercat.conf"
echo "  2. Check service status: sudo systemctl status ethercat"
echo "  3. If service doesn't start automatically, you may need to:"
echo "     sudo systemctl start ethercat"
echo ""
