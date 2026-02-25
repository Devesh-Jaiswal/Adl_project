#!/bin/bash

# Check if a directory path is provided as an argument
if [[ $# -ne 1 ]]; then
  echo "Usage: $0 <directory>"
  exit 1
fi

# Get the directory path from the command line argument
output_dir="$1"

# Check if the directory exists; if not, create it
if [[ ! -d "$output_dir" ]]; then
  echo "Directory $output_dir does not exist. Creating it now."
  mkdir -p "$output_dir"
fi

# Create images subdirectory if it doesn't exist
mkdir -p "$output_dir/images"

# Create default params.txt if it doesn't exist
if [[ ! -f "$output_dir/params.txt" ]]; then
  echo "Creating default params.txt with threshold values..."
  cat > "$output_dir/params.txt" << EOF
Minimum clearance: 0.5
Maximum clearance: 1.0
Average clearance: 0.5
Path length: 5.0
Smoothness: 10.0
Sharp turns: 1.0
Maximum angle: 15.0
EOF
fi

echo "Output directory: $output_dir"

echo "Building Pairs..."
python3 generate_samples.py "$output_dir"
if [[ $? -ne 0 ]]; then
  echo "generate_samples.py failed with an error."
  exit 1
fi

# Run the second Python script and echo output to the file
echo "Generating Images..."
python3 generate_image.py "$output_dir"
if [[ $? -ne 0 ]]; then
  echo "generate_image.py failed with an error."
  exit 1
fi