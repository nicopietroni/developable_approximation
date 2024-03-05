#!/bin/bash

# Set the path to the developable_decomposer program
DECOMP_PROGRAM="./build/developable_decomposer"

# Check if the program is available
command -v $DECOMP_PROGRAM >/dev/null 2>&1 || {
  echo >&2 "Error: $DECOMP_PROGRAM is not installed or not in the PATH. 
Please provide the correct path in the script."
  exit 1
}

# Array of directories containing .obj files
OBJ_DIRS_SYMM=(
#  "../test_data/01_architectural/symmetry"
#  "../test_data/02_garments/symmetry"
#  "../test_data/03_geometric/symmetry"
#  "../test_data/04_simple/symmetry"
#  "../test_data/05_medium/symmetry"
#  "../test_data/06_SelectedComparison/symmetry"
  "../test_data/08_fabrication/last_batch_michael/symmetry"
)

OBJ_DIRS_NO_SYMM=(
#  "../test_data/01_architectural/no_symmetry"
#  "../test_data/03_geometric/no_symmetry"
#  "../test_data/05_medium/no_symmetry"
#  "../test_data/06_SelectedComparison/no_symmetry"
"../test_data/08_fabrication/last_batch_michael/no_symmetry"
)

# Loop through each directory
for obj_dir in "${OBJ_DIRS_SYMM[@]}"; do
  # Check if the directory exists
  if [ ! -d "$obj_dir" ]; then
    echo "Error: Directory $obj_dir does not exist."
    continue
  fi

  # Loop through all .obj files in the directory
  for obj_file in "$obj_dir"/*.obj; do
    if [ -f "$obj_file" ]; then
      echo "Processing: $obj_file"
      
      # Run developable_decomposer on each .obj file
      $DECOMP_PROGRAM "$obj_file" batch -devel 0.01  -symmetry -finalsplit -svg
      $DECOMP_PROGRAM "$obj_file" batch -devel 0.015 -symmetry -finalsplit -svg
      $DECOMP_PROGRAM "$obj_file" batch -devel 0.02  -symmetry -finalsplit -svg
      $DECOMP_PROGRAM "$obj_file" batch -devel 0.025 -symmetry -finalsplit -svg

      $DECOMP_PROGRAM "$obj_file" batch -devel 0.01  -maxs 6 -symmetry -finalsplit -svg
      $DECOMP_PROGRAM "$obj_file" batch -devel 0.015 -maxs 6 -symmetry -finalsplit -svg
      $DECOMP_PROGRAM "$obj_file" batch -devel 0.02  -maxs 6 -symmetry -finalsplit -svg
      $DECOMP_PROGRAM "$obj_file" batch -devel 0.025 -maxs 6 -symmetry -finalsplit -svg

      $DECOMP_PROGRAM "$obj_file" batch -devel 0.01  -symmetry -svg
      $DECOMP_PROGRAM "$obj_file" batch -devel 0.015 -symmetry -svg
      $DECOMP_PROGRAM "$obj_file" batch -devel 0.02  -symmetry -svg
      $DECOMP_PROGRAM "$obj_file" batch -devel 0.025 -symmetry -svg

      $DECOMP_PROGRAM "$obj_file" batch -devel 0.01  -maxs 6 -symmetry -svg
      $DECOMP_PROGRAM "$obj_file" batch -devel 0.015 -maxs 6 -symmetry -svg
      $DECOMP_PROGRAM "$obj_file" batch -devel 0.02  -maxs 6 -symmetry -svg
      $DECOMP_PROGRAM "$obj_file" batch -devel 0.025 -maxs 6 -symmetry -svg

#      $DECOMP_PROGRAM "$obj_file" batch -devel 0.01 -smoothfact 1 -symmetry -finalsplit -svg
#      $DECOMP_PROGRAM "$obj_file" batch -devel 0.015 -smoothfact 1 -symmetry -finalsplit -svg
#      $DECOMP_PROGRAM "$obj_file" batch -devel 0.02 -smoothfact 1 -symmetry -finalsplit -svg
#      $DECOMP_PROGRAM "$obj_file" batch -devel 0.025 -smoothfact 1 -symmetry -finalsplit -svg
#      $DECOMP_PROGRAM "$obj_file" batch -devel 0.01 -smoothfact 1.5 -symmetry -finalsplit
#      $DECOMP_PROGRAM "$obj_file" batch -devel 0.015 -smoothfact 1.5 -symmetry -finalsplit
#      $DECOMP_PROGRAM "$obj_file" batch -devel 0.02 -smoothfact 1.5 -symmetry -finalsplit
#      $DECOMP_PROGRAM "$obj_file" batch -devel 0.025 -smoothfact 1.5 -symmetry -finalsplit

#      $DECOMP_PROGRAM "$obj_file" batch -devel 0.01 -smoothfact 2.0 -symmetry -finalsplit
#      $DECOMP_PROGRAM "$obj_file" batch -devel 0.015 -smoothfact 2.0 -symmetry -finalsplit
#      $DECOMP_PROGRAM "$obj_file" batch -devel 0.02 -smoothfact 2.0 -symmetry -finalsplit
#      $DECOMP_PROGRAM "$obj_file" batch -devel 0.025 -smoothfact 2.0 -symmetry -finalsplit

#      $DECOMP_PROGRAM "$obj_file" batch -devel 0.01 -smoothfact 1 -symmetry
#      $DECOMP_PROGRAM "$obj_file" batch -devel 0.015 -smoothfact 1 -symmetry
#      $DECOMP_PROGRAM "$obj_file" batch -devel 0.02 -smoothfact 1 -symmetry
#      $DECOMP_PROGRAM "$obj_file" batch -devel 0.025 -smoothfact 1 -symmetry

#      $DECOMP_PROGRAM "$obj_file" batch -devel 0.01 -smoothfact 1.5 -symmetry
#      $DECOMP_PROGRAM "$obj_file" batch -devel 0.015 -smoothfact 1.5 -symmetry
#      $DECOMP_PROGRAM "$obj_file" batch -devel 0.02 -smoothfact 1.5 -symmetry
#      $DECOMP_PROGRAM "$obj_file" batch -devel 0.025 -smoothfact 1.5 -symmetry

#      $DECOMP_PROGRAM "$obj_file" batch -devel 0.01 -smoothfact 2.0 -symmetry
#      $DECOMP_PROGRAM "$obj_file" batch -devel 0.015 -smoothfact 2.0 -symmetry -svg
#      $DECOMP_PROGRAM "$obj_file" batch -devel 0.02 -smoothfact 2.0 -symmetry
#      $DECOMP_PROGRAM "$obj_file" batch -devel 0.025 -smoothfact 2.0 -symmetry -svg
      echo "Done processing: $obj_file"
    fi
  done
done

# Loop through each directory
for obj_dir in "${OBJ_DIRS_NO_SYMM[@]}"; do
  # Check if the directory exists
  if [ ! -d "$obj_dir" ]; then
    echo "Error: Directory $obj_dir does not exist."
    continue
  fi

  # Loop through all .obj files in the directory
  for obj_file in "$obj_dir"/*.obj; do
    if [ -f "$obj_file" ]; then
      echo "Processing: $obj_file"

    $DECOMP_PROGRAM "$obj_file" batch -devel 0.01  -finalsplit -svg
    $DECOMP_PROGRAM "$obj_file" batch -devel 0.015 -finalsplit -svg
    $DECOMP_PROGRAM "$obj_file" batch -devel 0.02  -finalsplit -svg
    $DECOMP_PROGRAM "$obj_file" batch -devel 0.025 -finalsplit -svg

    $DECOMP_PROGRAM "$obj_file" batch -devel 0.01  -maxs 6 -finalsplit -svg
    $DECOMP_PROGRAM "$obj_file" batch -devel 0.015 -maxs 6 -finalsplit -svg
    $DECOMP_PROGRAM "$obj_file" batch -devel 0.02  -maxs 6 -finalsplit -svg
    $DECOMP_PROGRAM "$obj_file" batch -devel 0.025 -maxs 6 -finalsplit -svg

    $DECOMP_PROGRAM "$obj_file" batch -devel 0.01  -svg
    $DECOMP_PROGRAM "$obj_file" batch -devel 0.015 -svg
    $DECOMP_PROGRAM "$obj_file" batch -devel 0.02  -svg
    $DECOMP_PROGRAM "$obj_file" batch -devel 0.025 -svg

    $DECOMP_PROGRAM "$obj_file" batch -devel 0.01  -maxs 6 -svg
    $DECOMP_PROGRAM "$obj_file" batch -devel 0.015 -maxs 6 -svg
    $DECOMP_PROGRAM "$obj_file" batch -devel 0.02  -maxs 6 -svg
    $DECOMP_PROGRAM "$obj_file" batch -devel 0.025 -maxs 6 -svg

      # Run developable_decomposer on each .obj file
#      $DECOMP_PROGRAM "$obj_file" batch -devel 0.01 -smoothfact 1 -finalsplit
#      $DECOMP_PROGRAM "$obj_file" batch -devel 0.015 -smoothfact 1 -finalsplit
#      $DECOMP_PROGRAM "$obj_file" batch -devel 0.02 -smoothfact 1 -finalsplit
#      $DECOMP_PROGRAM "$obj_file" batch -devel 0.025 -smoothfact 1 -finalsplit

#      $DECOMP_PROGRAM "$obj_file" batch -devel 0.01 -smoothfact 1.5 -finalsplit
#      $DECOMP_PROGRAM "$obj_file" batch -devel 0.015 -smoothfact 1.5 -finalsplit
#      $DECOMP_PROGRAM "$obj_file" batch -devel 0.02 -smoothfact 1.5 -finalsplit
#      $DECOMP_PROGRAM "$obj_file" batch -devel 0.025 -smoothfact 1.5 -finalsplit

#      $DECOMP_PROGRAM "$obj_file" batch -devel 0.01 -smoothfact 2.0 -finalsplit
#      $DECOMP_PROGRAM "$obj_file" batch -devel 0.015 -smoothfact 2.0 -finalsplit
#      $DECOMP_PROGRAM "$obj_file" batch -devel 0.02 -smoothfact 2.0 -finalsplit
#      $DECOMP_PROGRAM "$obj_file" batch -devel 0.025 -smoothfact 2.0 -finalsplit

#      $DECOMP_PROGRAM "$obj_file" batch -devel 0.01 -smoothfact 1
#      $DECOMP_PROGRAM "$obj_file" batch -devel 0.015 -smoothfact 1
#      $DECOMP_PROGRAM "$obj_file" batch -devel 0.02 -smoothfact 1
#      $DECOMP_PROGRAM "$obj_file" batch -devel 0.025 -smoothfact 1

#      $DECOMP_PROGRAM "$obj_file" batch -devel 0.01 -smoothfact 1.5
#      $DECOMP_PROGRAM "$obj_file" batch -devel 0.015 -smoothfact 1.5
#      $DECOMP_PROGRAM "$obj_file" batch -devel 0.02 -smoothfact 1.5
#      $DECOMP_PROGRAM "$obj_file" batch -devel 0.025 -smoothfact 1.5

#      $DECOMP_PROGRAM "$obj_file" batch -devel 0.01 -smoothfact 2.0
#      $DECOMP_PROGRAM "$obj_file" batch -devel 0.015 -smoothfact 2.0 -svg
#      $DECOMP_PROGRAM "$obj_file" batch -devel 0.02 -smoothfact 2.0
#      $DECOMP_PROGRAM "$obj_file" batch -devel 0.025 -smoothfact 2.0 -svg
      echo "Done processing: $obj_file"
    fi
  done
done

echo "All .obj files in specified directories processed."



