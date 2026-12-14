#!/bin/bash
set -e
cd "$(dirname "$0")"

IMAGE_NAME="rad_check_sim_image"

rm -rf ./tmp_sources
mkdir -p ./tmp_sources

if [ -d "../src" ]; then
  if [ ! -d "../src/ros2_iiwa" ] || [ ! -d "../src/ros2_fra2mo" ]; then
    echo "Error: Missing external dependencies in ../src (ros2_iiwa / ros2_fra2mo)."
    echo "Run 'vcs import src < dependencies.repos' from the repository root first."
    exit 1
  fi
  cp -r ../src/* ./tmp_sources
else
  echo "Error: Source directory ../src does not exist."
  exit 1
fi

if docker build --network=host -t "$IMAGE_NAME" -f ./Dockerfile .; then
  rm -rf ./tmp_sources
  echo "Build completed. Start the container with: ./docker_run_container.sh"
else
  rm -rf ./tmp_sources
  echo "Build failed."
  exit 1
fi
