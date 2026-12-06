#ifndef DEFLECTOMETRY_LINEARALGEBRA_H
#define DEFLECTOMETRY_LINEARALGEBRA_H

// The only way into Eigen for this project: never include <Eigen/...> directly.
//
// G+Smo includes Eigen 5 (the same one as ours, see EIGEN5_ROOT in src/CMakeLists.txt) with the macro
// Eigen defined as gsEigen, so its Eigen lives in namespace gsEigen. The include guards are Eigen's own,
// so a source file can see Eigen only once, in one namespace. The alias below makes our Eigen:: names
// refer to G+Smo's types, so they can be passed to G+Smo directly.
//
// G+Smo's settings come with it, for every file using Eigen:
// - Eigen::Index is int (EIGEN_DEFAULT_DENSE_INDEX_TYPE in gsCore/gsConfig.h), not std::ptrdiff_t.
// - real_t, index_t and short_t are macros, so we must not use these names.
// - eigen_assert is GISMO_ASSERT, which throws instead of aborting.
// - opencv2/core/eigen.hpp needs OPENCV_DISABLE_EIGEN_TENSOR_SUPPORT defined before it: the Tensor module
//   would reopen namespace Eigen, which is an alias here.
#include <gsCore/gsLinearAlgebra.h>

namespace Eigen = gsEigen;

#endif // DEFLECTOMETRY_LINEARALGEBRA_H
