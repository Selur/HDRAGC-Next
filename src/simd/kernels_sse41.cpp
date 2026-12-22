// SPDX-License-Identifier: GPL-3.0-only
// Kernels for one instruction set: the flags of this file's library decide which (see CMakeLists.txt).
#include "simd/kernels_impl.hpp"

namespace hdragc {
const KernelTable& kernelsSSE41() { return table(); }
}  // namespace hdragc
