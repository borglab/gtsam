/* ----------------------------------------------------------------------------

 * GTSAM Copyright 2010, Georgia Tech Research Corporation,
 * Atlanta, Georgia 30332-0415
 * All Rights Reserved
 * Authors: Frank Dellaert, et al. (see THANKS for the full author list)

 * See LICENSE for the license information

 * -------------------------------------------------------------------------- */

/**
 * @file NoiseModel.h
 * @date  Jan 13, 2010
 * @author Richard Roberts
 * @author Frank Dellaert
 */

#pragma once

#include <gtsam/base/Manifold.h>
#include <gtsam/base/Matrix.h>
#include <gtsam/base/MatrixConstants.h>
#include <gtsam/base/Testable.h>
#include <gtsam/base/std_optional_serialization.h>
#include <gtsam/dllexport.h>
#include <gtsam/linear/LossFunctions.h>

#if GTSAM_ENABLE_BOOST_SERIALIZATION
#include <boost/serialization/nvp.hpp>
#include <boost/serialization/extended_type_info.hpp>
#include <boost/serialization/singleton.hpp>
#include <boost/serialization/shared_ptr.hpp>
#endif

#include <limits>
#include <optional>
#include <type_traits>

namespace gtsam {

  /// All noise models live in the noiseModel namespace
  namespace noiseModel {

    // Forward declaration
    class Gaussian;
    class Diagonal;
    class Constrained;
    class Isotropic;
    class Unit;
    class RobustModel;

    //---------------------------------------------------------------------------------------

    /**
     * noiseModel::Base is the abstract base class for all noise models.
     *
     * Noise models must implement a 'whiten' function to normalize an error vector,
     * and an 'unwhiten' function to unnormalize an error vector.
     */
    class GTSAM_EXPORT Base {

    public:
      typedef std::shared_ptr<Base> shared_ptr;

    protected:

      size_t dim_;

    public:

      /// primary constructor @param dim is the dimension of the model
      Base(size_t dim = 1):dim_(dim) {}
      virtual ~Base() {}

      /// true if a constrained noise model, saves slow/clumsy dynamic casting
      virtual bool isConstrained() const { return false; } // default false

      /// true if a unit noise model, saves slow/clumsy dynamic casting
      virtual bool isUnit() const { return false; }  // default false

      /// Dimensionality
      inline size_t dim() const { return dim_;}

      virtual void print(const std::string& name = "") const = 0;

      virtual bool equals(const Base& expected, double tol=1e-9) const = 0;

      /// Calculate standard deviations
      virtual Vector sigmas() const;

      /// Whiten an error vector.
      virtual Vector whiten(const Vector& v) const = 0;

      /// Whiten a matrix.
      virtual Matrix Whiten(const Matrix& H) const = 0;

      /// Unwhiten an error vector.
      virtual Vector unwhiten(const Vector& v) const = 0;

      /// Squared Mahalanobis distance v'*R'*R*v = <R*v,R*v>
      virtual double squaredMahalanobisDistance(const Vector& v) const;

      /// Mahalanobis distance
      virtual double mahalanobisDistance(const Vector& v) const {
        return std::sqrt(squaredMahalanobisDistance(v));
      }

      /// Loss function, input is squared Mahalanobis distance.
      virtual double loss(const double squared_distance) const {
        return 0.5 * squared_distance;
      }

      /**
       * Evaluate the loss of an unwhitened residual v. Unlike the
       * squared-distance overload, this retains the individual components
       * and their signs for scalar robust losses.
       * The default delegates to the squared-distance loss.
       */
      virtual double loss(const Vector& v) const {
        return loss(squaredMahalanobisDistance(v));
      }

      /**
       * Whiten an augmented linear system [A | b] in place.
       * The final column contains the right-hand side.
       * Robust models determine their weights from that column.
       * All WhitenSystem overloads must give mathematically equivalent results
       * for the same system, regardless of how A and b are partitioned.
       * The default delegates to the separate matrix and vector overload.
       */
      virtual void WhitenSystem(Eigen::Block<Matrix> Ab) const;

      virtual void WhitenSystem(std::vector<Matrix>& A, Vector& b) const = 0;
      virtual void WhitenSystem(Matrix& A, Vector& b) const = 0;
      virtual void WhitenSystem(Matrix& A1, Matrix& A2, Vector& b) const = 0;
      virtual void WhitenSystem(Matrix& A1, Matrix& A2, Matrix& A3, Vector& b) const = 0;

      /** in-place whiten, override if can be done more efficiently */
      virtual void whitenInPlace(Vector& v) const {
        v = whiten(v);
      }

      /** in-place unwhiten, override if can be done more efficiently */
      virtual void unwhitenInPlace(Vector& v) const {
        v = unwhiten(v);
      }

      /** in-place whiten, override if can be done more efficiently */
      virtual void whitenInPlace(Eigen::Block<Vector>& v) const {
        v = whiten(v);
      }

      /** in-place unwhiten, override if can be done more efficiently */
      virtual void unwhitenInPlace(Eigen::Block<Vector>& v) const {
        v = unwhiten(v);
      }

      /** Useful function for robust noise models to get the unweighted but whitened error */
      virtual Vector unweightedWhiten(const Vector& v) const {
        return whiten(v);
      }

      /** get the weight from the effective loss function on residual vector v */
      virtual double weight(const Vector& v) const { return 1.0; }

    private:
#if GTSAM_ENABLE_BOOST_SERIALIZATION
      /** Serialization function */
      friend class boost::serialization::access;
      template<class ARCHIVE>
      void serialize(ARCHIVE & ar, const unsigned int /*version*/) {
        ar & BOOST_SERIALIZATION_NVP(dim_);
      }
#endif
    };

    //---------------------------------------------------------------------------------------
    /// Return true if the model dimension matches the manifold dimension.
    template <class T>
    inline bool matchesDimension(const Base& model, const T& measured) {
      static_assert(IsManifold<T>::value,
                    "noiseModel::matchesDimension requires a manifold type.");
      if constexpr (traits<T>::dimension == Eigen::Dynamic) {
        return model.dim() == traits<T>::GetDimension(measured);
      } else {
        return model.dim() == static_cast<size_t>(traits<T>::dimension);
      }
    }

    /**
     * Gaussian implements the mathematical model
     *  |R*x|^2 = |y|^2 with R'*R=inv(Sigma)
     * where
     *   y = whiten(x) = R*x
     *   x = unwhiten(x) = inv(R)*y
     * as indeed
     *   |y|^2 = y'*y = x'*R'*R*x
     * Various derived classes are available that are more efficient.
     * The named constructors return a shared_ptr because, when the smart flag is true,
     * the underlying object might be a derived class such as Diagonal.
     */
    class GTSAM_EXPORT Gaussian: public Base {

    protected:

      /** Matrix square root of information matrix (R) */
      std::optional<Matrix> sqrt_information_;

    private:

      /**
       * Return R itself, but note that Whiten(H) is cheaper than R*H
       */
      const Matrix& thisR() const {
        // should never happen
        if (!sqrt_information_) throw std::runtime_error("Gaussian: has no R matrix");
        return *sqrt_information_;
      }

      /// Compute the log of |R|. Used for computing log(|Σ|)
      virtual double logDetR() const;

    public:

      typedef std::shared_ptr<Gaussian> shared_ptr;

      /** constructor takes square root information matrix */
      Gaussian(size_t dim = 1,
               const std::optional<Matrix>& sqrt_information = {})
          : Base(dim), sqrt_information_(sqrt_information) {}

      ~Gaussian() override {}

      /**
       * A Gaussian noise model created by specifying a square root information matrix.
       * @param R The (upper-triangular) square root information matrix
       * @param smart check if can be simplified to derived class
       */
      static shared_ptr SqrtInformation(const Matrix& R, bool smart = true);

      /**
       * A Gaussian noise model created by specifying an information matrix.
       * @param M The information matrix. It can be singular, for example if
       * only the position of a pose is measured. The model then has no
       * covariance: covariance(), sigmas() and unwhiten() need the inverse of
       * R, so don't use them.
       * @param smart check if can be simplified to derived class
       * @throws std::invalid_argument if M is indefinite, except for rounding
       * errors. With the diagonal scaled to 1, eigenvalues between -1e-4 and 0
       * count as zero. That is enough for input with six digits, and it changes
       * M(i, j) by at most 1e-4 * sqrt(M(i, i) * M(j, j)). Below 1e-9 of the
       * largest diagonal entry, M can be indefinite, because marginalization
       * leaves such roundoff for variables without information.
       */
      static shared_ptr Information(const Matrix& M, bool smart = true);

      /**
       * A Gaussian noise model created by specifying a covariance matrix.
       * @param covariance The square covariance Matrix. Variances of zero
       * aren't supported, and give infinite or NaN values.
       * @param smart check if can be simplified to derived class. A singular
       * covariance has no inverse, so this keeps only its variances, if all of
       * them are positive. A covariance also counts as singular if the other
       * variables explain a variance up to roundoff, 4 * n * epsilon of it.
       * @throws std::invalid_argument if it is indefinite. Eigenvalues between
       * -1e-4 and 0 count as zero, as in Information().
       */
      static shared_ptr Covariance(const Matrix& covariance, bool smart = true);

      void print(const std::string& name) const override;
      bool equals(const Base& expected, double tol=1e-9) const override;
      Vector sigmas() const override;
      Vector whiten(const Vector& v) const override;
      Vector unwhiten(const Vector& v) const override;
      void unwhitenInPlace(Vector& v) const override;
      void unwhitenInPlace(Eigen::Block<Vector>& v) const override;

      /**
       * Multiply a derivative with R (derivative of whiten)
       * Equivalent to whitening each column of the input matrix.
       */
      Matrix Whiten(const Matrix& H) const override;

      /**
       * In-place version
       */
      virtual void WhitenInPlace(Matrix& H) const;

      /**
       * In-place version
       */
      virtual void WhitenInPlace(Eigen::Block<Matrix> H) const;

      /// Whiten all columns of [A | b] with the same Gaussian transform.
      void WhitenSystem(Eigen::Block<Matrix> Ab) const override;
      void WhitenSystem(std::vector<Matrix>& A, Vector& b) const override;
      void WhitenSystem(Matrix& A, Vector& b) const override;
      void WhitenSystem(Matrix& A1, Matrix& A2, Vector& b) const override;
      void WhitenSystem(Matrix& A1, Matrix& A2, Matrix& A3, Vector& b) const override;

      /**
       * Apply appropriately weighted QR factorization to the system [A b]
       *               Q'  *   [A b]  =  [R d]
       * Dimensions: (r*m) * m*(n+1) = r*(n+1), where r <= min(m,n).
       * This routine performs an in-place factorization on Ab.
       * Below-diagonal elements are set to zero by this routine.
       * Exact rows take priority in the original variable order. Finite pivots
       * use a weighted, scale-aware rank test, including weak observations.
       * All front sizes use Eigen QR with a row-pivoted, one-column
       * Householder fallback. Elimination preserves square-root form without
       * forming normal equations.
       * @param Ab is the m*(n+1) augmented system matrix [A b]
       * @return Empty SharedDiagonal() noise model: R,d are whitened
       */
      virtual std::shared_ptr<Diagonal> QR(Matrix& Ab) const;

      /// Return R itself, but note that Whiten(H) is cheaper than R*H
      virtual Matrix R() const { return thisR();}

      /// Compute information matrix
      virtual Matrix information() const;

      /// Compute covariance matrix
      virtual Matrix covariance() const;

      /// Compute the log of |Σ|
      double logDeterminant() const;

      /**
       * @brief Compute the negative log of the normalization constant
       * for a Gaussian noise model k = 1/\sqrt(|2πΣ|).
       * 
       * @return double 
       */
      double negLogConstant() const;

     private:
#if GTSAM_ENABLE_BOOST_SERIALIZATION
      /** Serialization function */
      friend class boost::serialization::access;
      template<class ARCHIVE>
      void serialize(ARCHIVE & ar, const unsigned int /*version*/) {
        ar & BOOST_SERIALIZATION_BASE_OBJECT_NVP(Base);
        ar & BOOST_SERIALIZATION_NVP(sqrt_information_);
      }
#endif
    }; // Gaussian

    //---------------------------------------------------------------------------------------

    /**
     * A diagonal noise model implements a diagonal covariance matrix, with the
     * elements of the diagonal specified in a Vector.  This class has no public
     * constructors, instead, use the static constructor functions Sigmas etc...
     */
    class GTSAM_EXPORT Diagonal : public Gaussian {
    protected:

      /**
       * Standard deviations (sigmas), their inverse and inverse square (weights/precisions)
       * These are all computed at construction: the idea is to use one shared model
       * where computation is done only once, the common use case in many problems.
       */
      Vector sigmas_, invsigmas_, precisions_;

      /** constructor to allow for disabling initialization of invsigmas */
      Diagonal(const Vector& sigmas);

      /// Compute the log of |R|. Used for computing log(|Σ|)
      virtual double logDetR() const override;

    public:
      /** constructor - no initializations, for serialization */
      Diagonal();

      typedef std::shared_ptr<Diagonal> shared_ptr;

      ~Diagonal() override {}

      /**
       * A diagonal noise model created by specifying a Vector of sigmas, i.e.
       * standard deviations, the diagonal of the square root covariance matrix.
       */
      static shared_ptr Sigmas(const Vector& sigmas, bool smart = true);

      /**
       * A diagonal noise model created by specifying a Vector of variances, i.e.
       * i.e. the diagonal of the covariance matrix.
       * @param variances A vector containing the variances of this noise model
       * @param smart check if can be simplified to derived class
       */
      static shared_ptr Variances(const Vector& variances, bool smart = true);

      /**
       * A diagonal noise model created by specifying a Vector of precisions, i.e.
       * i.e. the diagonal of the information matrix, i.e., weights
       */
      static shared_ptr Precisions(const Vector& precisions, bool smart = true);

      void print(const std::string& name) const override;
      Vector sigmas() const override { return sigmas_; }
      /// Return standard deviations without copying.
      inline const Vector& sigmasRef() const { return sigmas_; }
      Vector whiten(const Vector& v) const override;
      Vector unwhiten(const Vector& v) const override;
      void whitenInPlace(Vector& v) const override;
      void unwhitenInPlace(Vector& v) const override;
      Matrix Whiten(const Matrix& H) const override;
      void WhitenInPlace(Matrix& H) const override;
      void WhitenInPlace(Eigen::Block<Matrix> H) const override;
      void whitenInPlace(Eigen::Block<Vector>& v) const override;
      void unwhitenInPlace(Eigen::Block<Vector>& v) const override;

      /**
       * Return standard deviations (sqrt of diagonal)
       */
      inline double sigma(size_t i) const { return sigmas_(i); }

      /**
       * Return sqrt precisions
       */
      inline const Vector& invsigmas() const { return invsigmas_; }
      inline double invsigma(size_t i) const {return invsigmas_(i);}

      /**
       * Return precisions
       */
      inline const Vector& precisions() const { return precisions_; }
      inline double precision(size_t i) const {return precisions_(i);}

      /**
       * Return R itself, but note that Whiten(H) is cheaper than R*H
       */
      Matrix R() const override {
        return invsigmas().asDiagonal();
      }

    private:
#if GTSAM_ENABLE_BOOST_SERIALIZATION
      /** Serialization function */
      friend class boost::serialization::access;
      template<class ARCHIVE>
      void serialize(ARCHIVE & ar, const unsigned int /*version*/) {
        ar & BOOST_SERIALIZATION_BASE_OBJECT_NVP(Gaussian);
        ar & BOOST_SERIALIZATION_NVP(sigmas_);
        ar & BOOST_SERIALIZATION_NVP(invsigmas_);
        // precisions_ is not archived, so compute it as the constructors do. A
        // zero sigma has infinite precision, also in Constrained.
        if (ARCHIVE::is_loading::value)
          precisions_ = sigmas_.array().inverse().square();
      }
#endif
    }; // Diagonal

    //---------------------------------------------------------------------------------------

    /**
     * A Constrained constrained model is a specialization of Diagonal which allows
     * some or all of the sigmas to be zero, forcing the error to be zero there.
     * All other Gaussian models have a non-singular square-root information
     * matrix, unless they were created from a singular information matrix. This
     * class is specifically equipped to deal with singular covariances: whiten
     * will return zero on those components that have zero sigma *and* zero
     * error, unchanged otherwise.
     *
     * While a hard constraint may seem to be a case in which there is infinite error,
     * we do not ever produce an error value of infinity to allow for constraints
     * to actually be optimized rather than self-destructing if not initialized correctly.
     */
    class GTSAM_EXPORT Constrained : public Diagonal {
    protected:

      // Sigmas are contained in the base class
      Vector mu_; ///< Penalty function weight - needs to be large enough to dominate soft constraints

      /**
       * Constructor that prevents inf values from appearing in invsigmas,
       * while preserving infinite precisions for constrained entries.
       * Allows for specifying mu.
       */
      Constrained(const Vector& mu, const Vector& sigmas);

    public:

      typedef std::shared_ptr<Constrained> shared_ptr;

      /**
       * protected constructor takes sigmas.
       * prevents any inf values
       * from appearing in invsigmas or precisions.
       * mu set to large default value (1000.0)
       */
      Constrained(const Vector& sigmas = Z_1x1);

      ~Constrained() override {}

      /// true if a constrained noise mode, saves slow/clumsy dynamic casting
      bool isConstrained() const override { return true; }

      /// Return true if a particular dimension is free or constrained
      bool constrained(size_t i) const;

      /// Access mu as a vector
      const Vector& mu() const { return mu_; }

      /**
       * A diagonal noise model created by specifying a Vector of
       * standard deviations, some of which might be zero
       */
      static shared_ptr MixedSigmas(const Vector& mu, const Vector& sigmas);

      /**
       * A diagonal noise model created by specifying a Vector of
       * standard deviations, some of which might be zero
       */
      static shared_ptr MixedSigmas(const Vector& sigmas);

      /**
       * A diagonal noise model created by specifying a Vector of
       * standard deviations, some of which might be zero
       */
      static shared_ptr MixedSigmas(double m, const Vector& sigmas);

      /**
       * A diagonal noise model created by specifying a Vector of
       * standard deviations, some of which might be zero
       */
      static shared_ptr MixedVariances(const Vector& mu, const Vector& variances);
      static shared_ptr MixedVariances(const Vector& variances);

      /**
       * A diagonal noise model created by specifying a Vector of
       * precisions, some of which might be inf
       */
      static shared_ptr MixedPrecisions(const Vector& mu, const Vector& precisions);
      static shared_ptr MixedPrecisions(const Vector& precisions);

      /**
       * The squaredMahalanobisDistance function for a constrained noise model,
       * for non-constrained versions, uses sigmas, otherwise
       * uses the penalty function with mu
       */
      double squaredMahalanobisDistance(const Vector& v) const override;

      /** Fully constrained variations */
      static shared_ptr All(size_t dim) {
        return shared_ptr(new Constrained(Vector::Constant(dim, 1000.0), Vector::Constant(dim,0)));
      }

      /** Fully constrained variations */
      static shared_ptr All(size_t dim, const Vector& mu) {
        return shared_ptr(new Constrained(mu, Vector::Constant(dim,0)));
      }

      /** Fully constrained variations with a mu parameter */
      static shared_ptr All(size_t dim, double mu) {
        return shared_ptr(new Constrained(Vector::Constant(dim, mu), Vector::Constant(dim,0)));
      }

      void print(const std::string& name) const override;

      /// Calculates error vector with weights applied
      Vector whiten(const Vector& v) const override;
      void whitenInPlace(Vector& v) const override;
      void whitenInPlace(Eigen::Block<Vector>& v) const override;

      /// Whitening functions will perform partial whitening on rows
      /// with a non-zero sigma.  Other rows remain untouched.
      Matrix Whiten(const Matrix& H) const override;
      void WhitenInPlace(Matrix& H) const override;
      void WhitenInPlace(Eigen::Block<Matrix> H) const override;

      /**
       * Compute A' * diag(precisions) * A using constrained precisions.
       * Infinite precisions yield infinite entries where the row has support.
       */
      Matrix informationFromA(const Matrix& A) const;

      /**
       * Apply QR factorization to the system [A b], taking into account constraints
       *               Q'  *   [A b]  =  [R d]
       * Dimensions: (r*m) * m*(n+1) = r*(n+1), where r = min(m,n).
       * This routine performs an in-place factorization on Ab.
       * Below-diagonal elements are set to zero by this routine.
       * @param Ab is the m*(n+1) augmented system matrix [A b]
       * @return diagonal noise model can be all zeros, mixed, or not-constrained
       */
      Diagonal::shared_ptr QR(Matrix& Ab) const override;

      /**
       * Returns a Unit version of a constrained noise model in which
       * constrained sigmas remain constrained and the rest are unit scaled
       */
      shared_ptr unit() const;

    private:
#if GTSAM_ENABLE_BOOST_SERIALIZATION
      /** Serialization function */
      friend class boost::serialization::access;
      template<class ARCHIVE>
      void serialize(ARCHIVE & ar, const unsigned int /*version*/) {
        ar & BOOST_SERIALIZATION_BASE_OBJECT_NVP(Diagonal);
        ar & BOOST_SERIALIZATION_NVP(mu_);
        // As in the constructors, NaN counts as a hard constraint.
        if (ARCHIVE::is_loading::value) {
          precisions_ = precisions_.array().isNaN().select(
              std::numeric_limits<double>::infinity(), precisions_.array());
        }
      }
#endif

    }; // Constrained

    //---------------------------------------------------------------------------------------

    /**
     * An isotropic noise model corresponds to a scaled diagonal covariance
     * To construct, use one of the static methods
     */
    class GTSAM_EXPORT Isotropic : public Diagonal {
    protected:
      double sigma_, invsigma_;

      /** protected constructor takes sigma */
      Isotropic(size_t dim, double sigma) :
        Diagonal(Vector::Constant(dim, sigma)),sigma_(sigma),invsigma_(1.0/sigma) {}

      /// Compute the log of |R|. Used for computing log(|Σ|)
      virtual double logDetR() const override;

    public:

      /* dummy constructor to allow for serialization */
      Isotropic() : Diagonal(Vector1::Constant(1.0)),sigma_(1.0),invsigma_(1.0) {}

      ~Isotropic() override {}

      typedef std::shared_ptr<Isotropic> shared_ptr;

      /**
       * An isotropic noise model created by specifying a standard deviation sigma
       */
      static shared_ptr Sigma(size_t dim, double sigma, bool smart = true);

      /**
       * An isotropic noise model created by specifying a variance = sigma^2.
       * @param dim The dimension of this noise model
       * @param variance The variance of this noise model
       * @param smart check if can be simplified to derived class
       */
      static shared_ptr Variance(size_t dim, double variance, bool smart = true);

      /**
       * An isotropic noise model created by specifying a precision
       */
      static shared_ptr Precision(size_t dim, double precision, bool smart = true)  {
        return Variance(dim, 1.0/precision, smart);
      }

      void print(const std::string& name) const override;
      double squaredMahalanobisDistance(const Vector& v) const override;
      Vector whiten(const Vector& v) const override;
      Vector unwhiten(const Vector& v) const override;
      Matrix Whiten(const Matrix& H) const override;
      void WhitenInPlace(Matrix& H) const override;
      void whitenInPlace(Vector& v) const override;
      void WhitenInPlace(Eigen::Block<Matrix> H) const override;
      void unwhitenInPlace(Vector& v) const override;
      void unwhitenInPlace(Eigen::Block<Vector>& v) const override;

      /**
       * Return standard deviation
       */
      inline double sigma() const { return sigma_; }

    private:
#if GTSAM_ENABLE_BOOST_SERIALIZATION
      /** Serialization function */
      friend class boost::serialization::access;
      template<class ARCHIVE>
      void serialize(ARCHIVE & ar, const unsigned int /*version*/) {
        ar & BOOST_SERIALIZATION_BASE_OBJECT_NVP(Diagonal);
        ar & BOOST_SERIALIZATION_NVP(sigma_);
        ar & BOOST_SERIALIZATION_NVP(invsigma_);
      }
#endif

    };

    //---------------------------------------------------------------------------------------

    /**
     * Unit: i.i.d. unit-variance noise on all m dimensions.
     */
    class GTSAM_EXPORT Unit : public Isotropic {
    protected:
      /// Compute the log of |R|. Used for computing log(|Σ|)
      virtual double logDetR() const override;

    public:

      typedef std::shared_ptr<Unit> shared_ptr;

      /** constructor for serialization */
      Unit(size_t dim=1): Isotropic(dim,1.0) {}

      ~Unit() override {}

      /**
       * Create a unit covariance noise model
       */
      static shared_ptr Create(size_t dim) {
        return shared_ptr(new Unit(dim));
      }

      /**
       * Create a unit covariance noise model for a measurement type.
       * Reuse a cached instance for fixed-size types.
       */
      template <class T, std::enable_if_t<!std::is_integral_v<T>, int> = 0>
      static shared_ptr Create(const T& measured) {
        static_assert(IsManifold<T>::value,
                      "noiseModel::Unit::Create requires a manifold type.");
        if constexpr (traits<T>::dimension == Eigen::Dynamic) {
          return Create(traits<T>::GetDimension(measured));
        } else {
          static const shared_ptr kDefault =
              Create(static_cast<size_t>(traits<T>::dimension));
          return kDefault;
        }
      }

      /// true if a unit noise model, saves slow/clumsy dynamic casting
      bool isUnit() const override { return true; }

      void print(const std::string& name) const override;
      double squaredMahalanobisDistance(const Vector& v) const override;
      Vector whiten(const Vector& v) const override { return v; }
      Vector unwhiten(const Vector& v) const override { return v; }
      Matrix Whiten(const Matrix& H) const override { return H; }
      void WhitenInPlace(Matrix& /*H*/) const override {}
      void WhitenInPlace(Eigen::Block<Matrix> /*H*/) const override {}
      void whitenInPlace(Vector& /*v*/) const override {}
      void unwhitenInPlace(Vector& /*v*/) const override {}
      void whitenInPlace(Eigen::Block<Vector>& /*v*/) const override {}
      void unwhitenInPlace(Eigen::Block<Vector>& /*v*/) const override {}

    private:
#if GTSAM_ENABLE_BOOST_SERIALIZATION
      /** Serialization function */
      friend class boost::serialization::access;
      template<class ARCHIVE>
      void serialize(ARCHIVE & ar, const unsigned int /*version*/) {
        ar & BOOST_SERIALIZATION_BASE_OBJECT_NVP(Isotropic);
      }
#endif
    };

    /**
     *  Base class for robust error models
     *  The robust M-estimators above simply tell us how to re-weight the residual, and are
     *  isotropic kernels, in that they do not allow for correlated noise. They also have no way
     *  to scale the residual values, e.g., dividing by a single standard deviation.
     *  Hence, the actual robust noise model below does this scaling/whitening in sequence, by
     *  passing both a standard noise model and a robust estimator.
     *
     *  Taking as an example noise = Isotropic::Create(d, sigma),  we first divide the residuals
     *  uw = |Ax-b| by sigma by "whitening" the system (A,b), obtaining r = |Ax-b|/sigma, and
     *  then we pass the now whitened residual 'r' through the robust M-estimator.
     *  Linearization multiplies by sqrt(w), with weights evaluated at the
     *  linear-system right-hand side. The resulting Gaussian factor evaluates
     *  a quadratic approximation, 0.5 \sum w(r)*r^2, with those weights held
     *  fixed. Nonlinear factor error() instead evaluates the robust objective
     *  via loss(v); it is generally not the squared norm of whiten(v).
     *
     *  In other words, while sigma is expressed in the native residual units, a parameter like
     *  k in the Huber norm is expressed in whitened units, i.e., "nr of sigmas".
     */
    class GTSAM_EXPORT Robust : public Base {
    public:
      typedef std::shared_ptr<Robust> shared_ptr;

    protected:
      typedef mEstimator::Base RobustModel;
      typedef noiseModel::Base NoiseModel;

      RobustModel::shared_ptr robust_; ///< robust error function used
      NoiseModel::shared_ptr noise_;   ///< noise model used

    public:

      /// Default Constructor for serialization
      Robust() {}

      /**
       * Apply a robust estimator to a whitened measurement.
       * @param robust M-estimator used for reweighting.
       * @param noise Inner noise model with only soft measurement rows.
       * A Constrained model is valid if every row is soft, as can occur when
       * Diagonal::Sigmas selects it for small positive standard deviations.
       * Put hard constraints in a separate factor to preserve their row mask.
       * @throws std::invalid_argument if noise is null, contains a hard row,
       * or reports constraints without exposing the Constrained row mask.
       */
      Robust(const RobustModel::shared_ptr robust, const NoiseModel::shared_ptr noise)
          : Base(checkedDimension(noise)), robust_(robust), noise_(noise) {}

      /// Destructor
      ~Robust() override {}

      void print(const std::string& name) const override;
      bool equals(const Base& expected, double tol=1e-9) const override;

      /// Return the contained robust error function
      const RobustModel::shared_ptr& robust() const { return robust_; }

      /// Return the contained noise model
      const NoiseModel::shared_ptr& noise() const { return noise_; }

      // Functions below are dummy but necessary for the noiseModel::Base
      inline Vector whiten(const Vector& v) const override
      { Vector r = v; this->WhitenSystem(r); return r; }
      inline Matrix Whiten(const Matrix& A) const override
      { Vector b; Matrix B=A; this->WhitenSystem(B,b); return B; }
      inline Vector unwhiten(const Vector& /*v*/) const override
      { throw std::invalid_argument("unwhiten is not currently supported for robust noise models."); }
      inline void whitenInPlace(Vector& v) const override { this->WhitenSystem(v); }
      /**
       * Compute the block loss from a squared Mahalanobis distance. Use the
       * vector overload to respect Scalar reweighting and residual signs.
       */
      double loss(const double squared_distance) const override {
        return robust_->loss(std::sqrt(squared_distance));
      }

      /**
       * Evaluate the loss of an unwhitened residual v. Scalar mode sums
       * m-estimator losses at the negated whitened components, matching the
       * existing reweighting of the linear-system right-hand side -v.
       * Block mode evaluates the loss of the Mahalanobis distance.
       */
      double loss(const Vector& v) const override;

      // NOTE: This is special because in whiten the base version will do the re-weighting
      // which is incorrect!
      double squaredMahalanobisDistance(const Vector& v) const override {
        return noise_->squaredMahalanobisDistance(v);
      }

      // These are really robust iterated re-weighting support functions
      virtual void WhitenSystem(Vector& b) const;
      /// Whiten [A | b] before computing robust weights from its final column.
      void WhitenSystem(Eigen::Block<Matrix> Ab) const override;
      void WhitenSystem(std::vector<Matrix>& A, Vector& b) const override;
      void WhitenSystem(Matrix& A, Vector& b) const override;
      void WhitenSystem(Matrix& A1, Matrix& A2, Vector& b) const override;
      void WhitenSystem(Matrix& A1, Matrix& A2, Matrix& A3, Vector& b) const override;

      Vector unweightedWhiten(const Vector& v) const override;
      double weight(const Vector& v) const override;

      /// Construct a robust model with the same restrictions as the constructor.
      static shared_ptr Create(
        const RobustModel::shared_ptr &robust, const NoiseModel::shared_ptr noise);

    private:
      static size_t checkedDimension(const NoiseModel::shared_ptr& noise);

#if GTSAM_ENABLE_BOOST_SERIALIZATION
      /** Serialization function */
      friend class boost::serialization::access;
      template<class ARCHIVE>
      void serialize(ARCHIVE & ar, const unsigned int /*version*/) {
        ar & BOOST_SERIALIZATION_BASE_OBJECT_NVP(Base);
        ar & boost::serialization::make_nvp("robust_", robust_);
        ar & boost::serialization::make_nvp("noise_", noise_);
        if constexpr (ARCHIVE::is_loading::value) checkedDimension(noise_);
      }
#endif
    };

    /// Return the diagonal of a covariance or information matrix if none of its
    /// entries is negative and none of its correlations is above 1e-9, whatever
    /// the units of its variables.
    GTSAM_EXPORT std::optional<Vector> checkIfDiagonal(const Matrix& M);

    /// Create
    template <class T>
    Base::shared_ptr validOrDefault(const T& value,
                                    const Base::shared_ptr& model) {
      if (!model) return noiseModel::Unit::Create(value);
      if (noiseModel::matchesDimension(*model, value)) return model;
      throw std::runtime_error(
          "noiseModel::validOrDefault: mis-matched model dimension.");
    }

  } // namespace noiseModel

  /** 
   * Aliases. Deliberately not in noiseModel namespace.
   */
  typedef noiseModel::Base::shared_ptr SharedNoiseModel;
  typedef noiseModel::Gaussian::shared_ptr SharedGaussian;
  typedef noiseModel::Diagonal::shared_ptr SharedDiagonal;
  typedef noiseModel::Constrained::shared_ptr SharedConstrained;
  typedef noiseModel::Isotropic::shared_ptr SharedIsotropic;

  /// traits
  template<> struct traits<noiseModel::Gaussian> : public Testable<noiseModel::Gaussian> {};
  template<> struct traits<noiseModel::Diagonal> : public Testable<noiseModel::Diagonal> {};
  template<> struct traits<noiseModel::Constrained> : public Testable<noiseModel::Constrained> {};
  template<> struct traits<noiseModel::Isotropic> : public Testable<noiseModel::Isotropic> {};
  template<> struct traits<noiseModel::Unit> : public Testable<noiseModel::Unit> {};

} //\ namespace gtsam
