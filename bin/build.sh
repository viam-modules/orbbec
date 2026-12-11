#!/bin/bash
# set -e: exit with errors if anything fails
#     -u: it's an error to use an undefined variable
#     -x: print out every command before it runs
#     -o pipefail: if something in the middle of a pipeline fails, the whole thing fails
set -euxo pipefail

# Clean up any prior build
rm -rf build-conan

# Build the viam-orbbec module
#
# We want a static binary, so we turn off shared. C++20 is the minimum
# viam-cpp-sdk supports.

# We could just call `build` here with `--build=missing`, but we split this into two steps
# so we can ensure that all our dependencies are built consistently in `Release`, but that
# the actual module build gets built with an override to `RelWithDebInfo`, which we
# don't want to have accidentally affect our dependencies (it makes the build far too large).
# The override itself is derived from https://github.com/conan-io/conan/issues/12656.
#
if [ -f "./venv/bin/activate" ]; then
  echo 'sourcing virtual env'
  source ./venv/bin/activate
fi

# macOS pins the toolchain viamconan's darwin binaries are built with (see the Makefile).
PROFILE=default
if [ "$(uname -s)" = "Darwin" ]; then
  PROFILE=./etc/conan/macos.profile
fi

# Set CLANG_TIDY=True to run clang-tidy on the module as it builds (see conanfile.py).
CLANG_TIDY="${CLANG_TIDY:-False}"

conan install . \
      -pr:a "${PROFILE}" \
      --build=missing \
      -o "&:clang_tidy=${CLANG_TIDY}" \
      -o:a "viam-cpp-sdk/*:shared=False" \
      -s:a build_type=Release \
      -s:a compiler.cppstd=20

conan build . \
      -pr:a "${PROFILE}" \
      --output-folder=build-conan \
      --build=none \
      -o "&:clang_tidy=${CLANG_TIDY}" \
      -o:a "viam-cpp-sdk/*:shared=False" \
      -s:a build_type=Release \
      -s:a "&:build_type=RelWithDebInfo" \
      -s:a compiler.cppstd=20

