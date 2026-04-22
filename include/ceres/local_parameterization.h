// Compatibility shim: provide ceres::LocalParameterization when missing
// This header is used only when the system Ceres installation does not
// provide `ceres/local_parameterization.h` (older API). It declares the
// minimal interface expected by the project so source files can compile
// against newer Ceres installations.
#ifndef DRT_VIO_COMPAT_CERES_LOCAL_PARAMETERIZATION_H
#define DRT_VIO_COMPAT_CERES_LOCAL_PARAMETERIZATION_H

namespace ceres {

class LocalParameterization {
public:
    virtual ~LocalParameterization() {}
    // Increment the global parameter `x` by a local perturbation `delta`.
    virtual bool Plus(const double* x,
                      const double* delta,
                      double* x_plus_delta) const = 0;

    // Compute the Jacobian of the Plus operation at `x`.
    // The Jacobian has size (GlobalSize x LocalSize) stored row-major.
    virtual bool ComputeJacobian(const double* x,
                                 double* jacobian) const = 0;

    virtual int GlobalSize() const = 0;
    virtual int LocalSize() const = 0;
};

} // namespace ceres

#endif // DRT_VIO_COMPAT_CERES_LOCAL_PARAMETERIZATION_H

// Compatibility adapter: wrap a LocalParameterization as a Manifold and
// provide a macro to map Problem::SetParameterization(...) to
// Problem::SetManifold(..., WrapLocalParameterization(...)).
#include <ceres/manifold.h>
#include <Eigen/Dense>

namespace ceres {

class LocalParameterizationManifold : public Manifold {
public:
    explicit LocalParameterizationManifold(LocalParameterization* lp) : lp_(lp) {}
    ~LocalParameterizationManifold() override { delete lp_; }

    int AmbientSize() const override { return lp_->GlobalSize(); }
    int TangentSize() const override { return lp_->LocalSize(); }

    bool Plus(const double* x, const double* delta, double* x_plus_delta) const override {
        return lp_->Plus(x, delta, x_plus_delta);
    }

    bool PlusJacobian(const double* x, double* jacobian) const override {
        // lp_->ComputeJacobian returns GlobalSize x LocalSize row-major
        return lp_->ComputeJacobian(x, jacobian);
    }

    bool RightMultiplyByPlusJacobian(const double* x,
                                     const int num_rows,
                                     const double* ambient_matrix,
                                     double* tangent_matrix) const override {
        // Fallback to default implementation provided by Manifold.
        return Manifold::RightMultiplyByPlusJacobian(x, num_rows, ambient_matrix, tangent_matrix);
    }

    bool Minus(const double* y, const double* x, double* y_minus_x) const override {
        const int m = AmbientSize();
        const int n = TangentSize();
        Eigen::Map<const Eigen::Matrix<double, Eigen::Dynamic, 1>> Y(y, m);
        Eigen::Map<const Eigen::Matrix<double, Eigen::Dynamic, 1>> X(x, m);
        Eigen::Matrix<double, Eigen::Dynamic, 1> residual = Y - X;

        Eigen::Matrix<double, Eigen::Dynamic, Eigen::Dynamic> J(m, n);
        if (!lp_->ComputeJacobian(x, J.data())) return false;

        // Solve least squares J * delta = residual
        Eigen::Matrix<double, Eigen::Dynamic, 1> delta = J.colPivHouseholderQr().solve(residual);
        Eigen::Map<Eigen::Matrix<double, Eigen::Dynamic, 1>> Delta(y_minus_x, n);
        Delta = delta;
        return true;
    }

    bool MinusJacobian(const double* x, double* jacobian) const override {
        const int m = AmbientSize();
        const int n = TangentSize();
        // Create temporary storage for J in row-major order
        std::vector<double> Jdata(m * n);
        if (!lp_->ComputeJacobian(x, Jdata.data())) return false;
        using RowMajorMatrix = Eigen::Matrix<double, Eigen::Dynamic, Eigen::Dynamic, Eigen::RowMajor>;
        Eigen::Map<RowMajorMatrix> Jmap(Jdata.data(), m, n);

        // Pseudo-inverse: (J^T J)^{-1} J^T  => size n x m
        Eigen::Matrix<double, Eigen::Dynamic, Eigen::Dynamic> pinv =
            (Jmap.transpose() * Jmap).ldlt().solve(Jmap.transpose());

        Eigen::Map<Eigen::Matrix<double, Eigen::Dynamic, Eigen::Dynamic>> Jac(jacobian, n, m);
        Jac = pinv;
        return true;
    }

private:
    LocalParameterization* lp_;
};

inline Manifold* WrapLocalParameterization(LocalParameterization* lp) {
    return new LocalParameterizationManifold(lp);
}

} // namespace ceres

// Macro to map old API call to new API. It expands member calls like
// `problem.SetParameterization(ptr, lp)` to `problem.SetManifold(ptr, WrapLocalParameterization(lp))`.
#ifndef SetParameterization
#define SetParameterization(values, lp) SetManifold(values, ceres::WrapLocalParameterization(lp))
#endif
