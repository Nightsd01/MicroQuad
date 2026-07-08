#!/bin/bash

# Filter Test Runner Script
# Runs comprehensive unit tests for the MedianFilter and ExtendedKalmanFilter components

set -e  # Exit on any error

echo "🧪 Filter Test Runner"
echo "===================="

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
echo "🚀 Running filter tests..."
make test

echo ""
echo "✅ All tests completed successfully!"
echo ""
echo "📊 Test Summary:"
echo "   - MedianFilter: 23 test cases (constructor, sliding window, edge cases, regressions)"
echo "   - ExtendedKalmanFilter: 9 functional tests (yaw-only mag fusion, altitude"
echo "     sensor weighting, baro handoff, rejection gates, covariance health)"
echo ""
echo "🎯 To run specific tests:"
echo "   make test-median    # Run MedianFilter tests only"
echo "   make test-ekf       # Run ExtendedKalmanFilter tests only"
echo "   make test-direct    # Run test executables directly" 