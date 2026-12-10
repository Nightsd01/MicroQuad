#!/bin/bash

# Native Test Runner Script
# Runs filter, estimator, Alt-Hold controller, and PID regression tests.

set -e  # Exit on any error

echo "🧪 Native Test Runner"
echo "====================="

# Check if we're in the right directory
if [ ! -d "test" ]; then
    echo "❌ Error: test directory not found. Please run this script from the quadcopter_firmware directory."
    exit 1
fi

# Navigate to test directory
cd test

echo "📁 Working directory: $(pwd)"

# Clean previous build
echo "🧹 Cleaning previous build..."
make clean

# Build tests
echo "🔨 Building tests..."
make build

# Run tests
echo "🚀 Running tests..."
make test

echo ""
echo "✅ All tests completed successfully!"
echo ""
echo "📊 Test Summary:"
echo "   - MedianFilter: 23 test cases (constructor, sliding window, edge cases, regressions)"
echo "   - ExtendedKalmanFilter/GPS: 119 functional, robustness and fault-recovery tests"
echo "   - Alt-Hold/PID: 40 state-machine, takeoff-authority, landing-detection, gain, and timing regressions"
echo ""
echo "🎯 To run specific tests:"
echo "   make test-median    # Run MedianFilter tests only"
echo "   make test-ekf       # Run ExtendedKalmanFilter tests only"
echo "   make test-controller # Run Alt-Hold and PID tests only"
echo "   make test-direct    # Run test executables directly"
