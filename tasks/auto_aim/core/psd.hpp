#ifndef AUTO_AIM__CORE__PSD_HPP
#define AUTO_AIM__CORE__PSD_HPP
// 半正定（PSD）判定的唯一实现。
//
// 只检查"对称 + 对角非负"会把 [[1,2],[2,1]] 这类正对角但特征值为
// -1/3 的不定矩阵当成合法协方差，从而让不确定的位姿/状态/测量噪声
// 进入传播并伪装成"小协方差"。
//
// 合法奇异矩阵（全零 P0、某轴零方差）必须仍然被接受：这里用自伴
// 特征分解，按"最小特征值 >= -tol * max(1, |最大特征值|)"判定。
#include <Eigen/Eigenvalues>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>

namespace auto_aim::core
{
// 对称性检查：相对容差，避免大数值矩阵被绝对阈值误判。
template <typename Matrix>
bool symmetric_matrix(const Matrix & matrix, double tolerance = 1e-9)
{
  const auto rows = static_cast<std::size_t>(matrix.rows());
  if (matrix.cols() != matrix.rows() || rows == 0) return false;
  for (std::size_t i = 0; i < rows; ++i) {
    for (std::size_t j = i + 1; j < rows; ++j) {
      const double a = static_cast<double>(matrix(i, j));
      const double b = static_cast<double>(matrix(j, i));
      if (!std::isfinite(a) || !std::isfinite(b)) return false;
      const double scale = std::max({1.0, std::abs(a), std::abs(b)});
      if (std::abs(a - b) > tolerance * scale) return false;
    }
  }
  return true;
}

// 真正的半正定判定：对称 + 所有特征值 >= -tol*scale。允许奇异，拒绝不定。
template <typename Matrix>
bool is_positive_semidefinite(const Matrix & matrix, double tolerance = 1e-9)
{
  const auto rows = static_cast<std::size_t>(matrix.rows());
  if (rows == 0 || matrix.cols() != matrix.rows()) return false;
  for (std::size_t i = 0; i < rows; ++i) {
    for (std::size_t j = 0; j < rows; ++j) {
      if (!std::isfinite(static_cast<double>(matrix(i, j)))) return false;
    }
  }
  if (!symmetric_matrix(matrix, tolerance)) return false;

  Eigen::MatrixXd dense(static_cast<Eigen::Index>(rows), static_cast<Eigen::Index>(rows));
  for (std::size_t i = 0; i < rows; ++i) {
    for (std::size_t j = 0; j < rows; ++j) {
      dense(static_cast<Eigen::Index>(i), static_cast<Eigen::Index>(j)) =
        static_cast<double>(matrix(i, j));
    }
  }

  Eigen::SelfAdjointEigenSolver<Eigen::MatrixXd> solver(dense);
  if (solver.info() != Eigen::Success) return false;

  const double largest = solver.eigenvalues().cwiseAbs().maxCoeff();
  const double lower = solver.eigenvalues().minCoeff();
  return lower >= -tolerance * std::max(1.0, largest);
}

// std::array<std::array<double, N>, N> 适配。
template <std::size_t N>
bool is_positive_semidefinite(
  const std::array<std::array<double, N>, N> & matrix, double tolerance = 1e-9)
{
  Eigen::Matrix<double, static_cast<int>(N), static_cast<int>(N)> dense;
  for (std::size_t i = 0; i < N; ++i) {
    for (std::size_t j = 0; j < N; ++j) {
      if (!std::isfinite(matrix[i][j])) return false;
      dense(static_cast<int>(i), static_cast<int>(j)) = matrix[i][j];
    }
  }
  return is_positive_semidefinite(dense, tolerance);
}
}  // namespace auto_aim::core
#endif
