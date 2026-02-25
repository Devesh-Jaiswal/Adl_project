"""
generate_paths.py — Batch Path Generation Orchestrator
======================================================

This script orchestrates running the compiled C++ binary `GeneratePaths` on
a subset of environment files from the `data/` directory. It supports:

- Processing a specific range of files (for parallel batching)
- Resuming from where it left off if paths already exist
- Logging progress to a file

Usage:
    python3 generate_paths.py <n_samples> <start_id> <end_id> <algorithm>

Arguments:
    n_samples  — Number of path solutions to generate per environment
    start_id   — Index of the first environment file to process
    end_id     — Index of the last environment file to process
    algorithm  — Planning algorithm: "RRT" or "PRM"

Output:
    - Path files written to `paths-<algorithm>/` directory
    - Progress logged to `progress<start>_<end>.txt`
"""

import os
import subprocess
import sys
import random

# ─── Parse Command-Line Arguments ───────────────────────────────────────────
directory = 'data'                  # Source directory containing environment .txt files
n_samples = int(sys.argv[1])        # Number of path solutions per environment
files = os.listdir(directory)       # List all files in the data directory

l = int(sys.argv[2])                # Start index (inclusive) for file subset
r = int(sys.argv[3])                # End index (exclusive) for file subset
algorithm = sys.argv[4]             # Planning algorithm: "RRT" or "PRM"

# ─── Process Each Environment File in the Specified Range ────────────────────
for filename in files[l:r]:
    file_path = os.path.join(directory, filename)
    fp = open(f"progress{l}_{r}.txt", "a")      # Append-mode progress log

    if os.path.isfile(file_path):
            print(file_path)
            fp.write(f"Processing file: {file_path}\n")

            # ─── Resume Logic ────────────────────────────────────────────
            # If some paths were already generated for this file, skip them.
            # Each path solution in the output file is separated by '@'.
            st = 0                                          # Start from sample 0 by default
            folder = f'paths-{algorithm.lower()}'           # e.g., "paths-rrt" or "paths-prm"
            os.makedirs(folder, exist_ok=True)              # Create output folder if missing

            if filename in os.listdir(folder):
                with open(f'{folder}/{filename}') as f:
                    data = f.read().split('@')
                    st = len(data) - 1          # Number of already-generated paths
                    # (The last split element is empty after the final '@', hence -1)

            # ─── Generate Remaining Samples ──────────────────────────────
            for i in range(st, n_samples):
                try:
                    # Call the compiled C++ binary with the environment file and algorithm
                    # GeneratePaths will append the solution path to paths-<algo>/<filename>
                    result = subprocess.run(
                        ['./GeneratePaths', file_path, algorithm],
                        capture_output=True, text=True
                    )

                    if result.returncode == 0:
                        print(f"Successfully processed {filename} #{i}\n")
                        fp.write(f"Successfully processed {filename} #{i}\n")
                    else:
                        fp.write(f"Error processing {filename}")
                except Exception as e:
                    print(f"An error occurred while processing {filename} at try {i}: {e}")
