/* ----------------------------------------------------------------------------

 * GTSAM Copyright 2010, Georgia Tech Research Corporation,
 * Atlanta, Georgia 30332-0415
 * All Rights Reserved
 * Authors: Frank Dellaert, et al. (see THANKS for the full author list)

 * See LICENSE for the license information

 * -------------------------------------------------------------------------- */

/**
 * @file    JacobianFactor.cpp
 * @author  Richard Roberts
 * @author  Christian Potthast
 * @author  Frank Dellaert
 * @date    Dec 8, 2010
 */

#include <gtsam/base/CholeskyCheck.h>
#include <gtsam/base/FastMap.h>
#include <gtsam/base/Matrix.h>
#include <gtsam/base/cholesky.h>
#include <gtsam/base/debug.h>
#include <gtsam/base/timing.h>
#include <gtsam/inference/VariableSlots.h>
#include <gtsam/linear/BatchJacobianFactor.h>
#include <gtsam/linear/GaussianConditional.h>
#include <gtsam/linear/GaussianFactorGraph.h>
#include <gtsam/linear/JacobianFactor.h>
#include <gtsam/linear/Scatter.h>
#include <gtsam/linear/VectorValues.h>
#include <gtsam/linear/linearExceptions.h>

#include <algorithm>
#include <array>
#include <cassert>
#include <cmath>
#include <limits>
#include <sstream>
#include <stdexcept>

using namespace std;

namespace gtsam {

// Typedefs used in constructors below.
using Dims = std::vector<Key>;

/* ************************************************************************* */
JacobianFactor::JacobianFactor() : Ab_(Dims{1}, 0) { getb().setZero(); }

/* ************************************************************************* */
JacobianFactor::JacobianFactor(const GaussianFactor& gf) {
  // Copy the matrix data depending on what type of factor we're copying from
  if (const JacobianFactor* asJacobian =
          dynamic_cast<const JacobianFactor*>(&gf))
    *this = JacobianFactor(*asJacobian);
  else if (const HessianFactor* asHessian =
               dynamic_cast<const HessianFactor*>(&gf))
    *this = JacobianFactor(*asHessian);
  else if (const BatchJacobianFactorBase* asBatch =
               dynamic_cast<const BatchJacobianFactorBase*>(&gf))
    *this = asBatch->toJacobianFactor();
  else
    throw std::invalid_argument(
        "In JacobianFactor(const GaussianFactor& rhs), rhs is not a supported "
        "Jacobian-compatible factor");
}

/* ************************************************************************* */
JacobianFactor::JacobianFactor(const Vector& b_in) : Ab_(Dims{1}, b_in.size()) {
  getb() = b_in;
}

/* ************************************************************************* */
JacobianFactor::JacobianFactor(Key i1, const Matrix& A1, const Vector& b,
                               const SharedDiagonal& model)
    : Base(std::array<Key, 1>{{i1}}) {
  if (model && (DenseIndex)model->dim() != b.size())
    throw InvalidNoiseModel(b.size(), model->dim());
  if (A1.rows() != b.size()) throw InvalidMatrixBlock(b.size(), A1.rows());

  const std::array<size_t, 1> dims = {static_cast<size_t>(A1.cols())};
  Ab_ = VerticalBlockMatrix(dims, b.size(), true);
  Ab_(0) = A1;
  getb() = b;
  model_ = model;
}

/* ************************************************************************* */
JacobianFactor::JacobianFactor(const Key i1, const Matrix& A1, Key i2,
                               const Matrix& A2, const Vector& b,
                               const SharedDiagonal& model)
    : Base(std::array<Key, 2>{{i1, i2}}) {
  if (model && (DenseIndex)model->dim() != b.size())
    throw InvalidNoiseModel(b.size(), model->dim());
  if (A1.rows() != b.size()) throw InvalidMatrixBlock(b.size(), A1.rows());
  if (A2.rows() != b.size()) throw InvalidMatrixBlock(b.size(), A2.rows());

  const std::array<size_t, 2> dims = {static_cast<size_t>(A1.cols()),
                                      static_cast<size_t>(A2.cols())};
  Ab_ = VerticalBlockMatrix(dims, b.size(), true);
  Ab_(0) = A1;
  Ab_(1) = A2;
  getb() = b;
  model_ = model;
}

/* ************************************************************************* */
JacobianFactor::JacobianFactor(const Key i1, const Matrix& A1, Key i2,
                               const Matrix& A2, Key i3, const Matrix& A3,
                               const Vector& b, const SharedDiagonal& model)
    : Base(std::array<Key, 3>{{i1, i2, i3}}) {
  if (model && (DenseIndex)model->dim() != b.size())
    throw InvalidNoiseModel(b.size(), model->dim());
  if (A1.rows() != b.size()) throw InvalidMatrixBlock(b.size(), A1.rows());
  if (A2.rows() != b.size()) throw InvalidMatrixBlock(b.size(), A2.rows());
  if (A3.rows() != b.size()) throw InvalidMatrixBlock(b.size(), A3.rows());

  const std::array<size_t, 3> dims = {static_cast<size_t>(A1.cols()),
                                      static_cast<size_t>(A2.cols()),
                                      static_cast<size_t>(A3.cols())};
  Ab_ = VerticalBlockMatrix(dims, b.size(), true);
  Ab_(0) = A1;
  Ab_(1) = A2;
  Ab_(2) = A3;
  getb() = b;
  model_ = model;
}

/* ************************************************************************* */
JacobianFactor::JacobianFactor(const HessianFactor& factor)
    : Base(factor),
      Ab_(VerticalBlockMatrix::LikeActiveViewOf(factor.info(), factor.rows())) {
  // Copy Hessian into our matrix and then do in-place Cholesky
  Ab_.full() = factor.info().selfadjointView();

  // Do Cholesky on all but the constant term to get a Jacobian
  Matrix& Ab = Ab_.matrix();
  const DenseIndex n = factor.rows() - 1;
  const Vector information = Ab.diagonal().head(n);
  auto [rank, success] = choleskyCareful(Ab, static_cast<int>(n));
  const double fitted = Ab.col(n).head(rank).squaredNorm();
  const double tolerance =
      4.0 * static_cast<double>(n + 1) * std::numeric_limits<double>::epsilon();

  // A Jacobian has no gradient along a direction without information, so reject
  // a Hessian that has one. In a semidefinite matrix, the rest of the gradient,
  // squared, is at most the rest of the information times the constant term.
  // Eliminating others can leave a variable without information, but with
  // roundoff in its gradient. As in choleskyCareful, 0.1 is roundoff then. But
  // if the constant term is clearly too small for a sum of squares, this is a
  // QP, and the constant term says nothing about the gradient.
  if (success && static_cast<DenseIndex>(rank) < n) {
    const auto R = Ab.topLeftCorner(rank, n);
    const auto d = Ab.col(n).head(rank);
    const Vector gradientLeft = factor.linearTerm() - R.transpose() * d;
    const Vector informationLeft =
        (information - R.colwise().squaredNorm().transpose()).cwiseAbs();
    // Each sum in R' * d has roundoff itself, relative to its own terms
    const Vector roundoff =
        tolerance * (R.cwiseAbs().transpose() * d.cwiseAbs());
    const double constant = factor.constantTerm();
    const bool quadraticProgram = fitted > 0.01 && constant < 0.99 * fitted;
    const double scale = quadraticProgram ? 1.0 : std::max(1.0, constant);
    for (DenseIndex i = 0; i < n; ++i) {
      const bool lenient = information(i) < 1e-4 && !quadraticProgram;
      const double limit =
          std::max(lenient ? 0.1 : 1e-10, 100.0 * informationLeft(i));
      success &= gradientLeft(i) * gradientLeft(i) <=
                 limit * scale + roundoff(i) * roundoff(i);
    }
  }
  if (!success) throw IndeterminateSystemException(factor.keys().front());

  // What is left of the constant term gets its own row, unless it is roundoff.
  // It can be negative, for example in a QP. Then leave it out, as it does not
  // affect the solution.
  if (Ab(n, n) > std::max(1e-12, tolerance * fitted)) {
    Ab(rank, n) = std::sqrt(Ab(n, n));
    ++rank;
  }

  // Zero out lower triangle
  Ab.topRows(rank).triangularView<Eigen::StrictlyLower>().setZero();
  // FIXME: replace with triangular system
  Ab_.rowEnd() = rank;
  model_ = SharedDiagonal();  // is equivalent to Unit::Create(rank)
}

/* ************************************************************************* */
void JacobianFactor::checkAb(const SharedDiagonal& model,
                             const VerticalBlockMatrix& augmentedMatrix) const {
  // Check noise model dimension
  if (model && (DenseIndex)model->dim() != augmentedMatrix.rows())
    throw InvalidNoiseModel(augmentedMatrix.rows(), model->dim());

  // Check number of variables
  if ((DenseIndex)Base::keys_.size() != augmentedMatrix.nBlocks() - 1)
    throw std::invalid_argument(
        "Error in JacobianFactor constructor input. Number of provided keys "
        "plus one for the RHS vector must equal the number of provided "
        "matrix blocks.");

  // Check RHS dimension
  if (augmentedMatrix(augmentedMatrix.nBlocks() - 1).cols() != 1)
    throw std::invalid_argument(
        "Error in JacobianFactor constructor input. The last provided "
        "matrix block must be the RHS vector, but the last provided block "
        "had more than one column.");
}

/* ************************************************************************* */
// Helper functions for combine constructor
namespace {
std::tuple<FastVector<DenseIndex>, DenseIndex, DenseIndex> _countDims(
    const FastVector<JacobianFactor::shared_ptr>& factors,
    const FastVector<VariableSlots::const_iterator>& variableSlots) {
  gttic(countDims);
#ifdef GTSAM_EXTRA_CONSISTENCY_CHECKS
  FastVector<DenseIndex> varDims(variableSlots.size(),
                                 numeric_limits<DenseIndex>::max());
#else
  FastVector<DenseIndex> varDims(variableSlots.size(),
                                 numeric_limits<DenseIndex>::max());
#endif
  DenseIndex m = 0;
  DenseIndex n = 0;
  for (size_t jointVarpos = 0; jointVarpos < variableSlots.size();
       ++jointVarpos) {
    const VariableSlots::const_iterator& slots = variableSlots[jointVarpos];

    assert(slots->second.size() == factors.size());

    bool foundVariable = false;
    for (size_t sourceFactorI = 0; sourceFactorI < slots->second.size();
         ++sourceFactorI) {
      const size_t sourceVarpos = slots->second[sourceFactorI];
      if (sourceVarpos != VariableSlots::Empty) {
        const JacobianFactor& sourceFactor = *factors[sourceFactorI];
        if (sourceFactor.cols() > 1) {
          foundVariable = true;
          DenseIndex vardim =
              sourceFactor.getDim(sourceFactor.begin() + sourceVarpos);

#ifdef GTSAM_EXTRA_CONSISTENCY_CHECKS
          if (varDims[jointVarpos] == numeric_limits<DenseIndex>::max()) {
            varDims[jointVarpos] = vardim;
            n += vardim;
          } else {
            if (!(varDims[jointVarpos] == vardim)) {
              std::stringstream ss;
              ss << "Factor " << sourceFactorI << " variable "
                 << DefaultKeyFormatter(sourceFactor.keys()[sourceVarpos])
                 << " has different dimensionality of " << vardim
                 << " instead of " << varDims[jointVarpos];
              throw std::runtime_error(ss.str());
            }
          }
#else

          varDims[jointVarpos] = vardim;
          n += vardim;
          break;
#endif
        }
      }
    }

    if (!foundVariable)
      throw std::invalid_argument(
          "Unable to determine dimensionality for all variables");
  }

  for (const JacobianFactor::shared_ptr& factor : factors) {
    m += factor->rows();
  }

#if !defined(NDEBUG) && defined(GTSAM_EXTRA_CONSISTENCY_CHECKS)
  for (DenseIndex d : varDims) {
    assert(d != numeric_limits<DenseIndex>::max());
  }
#endif

  return std::make_tuple(std::move(varDims), m, n);
}

/* ************************************************************************* */
FastVector<JacobianFactor::shared_ptr> _convertOrCastToJacobians(
    const GaussianFactorGraph& factors) {
  gttic(Convert_to_Jacobians);
  FastVector<JacobianFactor::shared_ptr> jacobians;
  jacobians.reserve(factors.size());
  for (const GaussianFactor::shared_ptr& factor : factors) {
    if (factor) {
      if (JacobianFactor::shared_ptr jf =
              std::dynamic_pointer_cast<JacobianFactor>(factor))
        jacobians.push_back(jf);
      else
        jacobians.push_back(std::make_shared<JacobianFactor>(*factor));
    }
  }
  return jacobians;
}
}  // namespace

/* ************************************************************************* */
static std::vector<DenseIndex> _computeRowOffsets(
    const FastVector<JacobianFactor::shared_ptr>& jacobians) {
  std::vector<DenseIndex> rowOffsets;
  rowOffsets.reserve(jacobians.size());
  DenseIndex nextRow = 0;
  for (const auto& jacobian : jacobians) {
    rowOffsets.push_back(nextRow);
    const DenseIndex rows = jacobian->rows();
    if (rows > 0) {
      nextRow += rows;
    }
  }
  return rowOffsets;
}

void JacobianFactor::JacobianFactorHelper(
    const GaussianFactorGraph& graph,
    const FastVector<VariableSlots::const_iterator>& orderedSlots) {
  // Cast or convert to Jacobians
  FastVector<JacobianFactor::shared_ptr> jacobians =
      _convertOrCastToJacobians(graph);

  // Count dimensions
  const auto [varDims, m, n] = _countDims(jacobians, orderedSlots);

  // Precompute row offsets once to avoid recomputing row starts per slot.
  std::vector<DenseIndex> rowOffsets = _computeRowOffsets(jacobians);

  // Allocate matrix and copy keys in order
  gttic(allocate);
  Ab_ = VerticalBlockMatrix(varDims, m, true);  // Allocate augmented matrix
  Base::keys_.resize(orderedSlots.size());
  // Copy keys in order
  std::transform(
      orderedSlots.begin(), orderedSlots.end(), Base::keys_.begin(),
      [](const VariableSlots::const_iterator& it) { return it->first; });
  gttoc(allocate);

  // Loop over slots in combined factor and copy blocks from source factors
  gttic(copy_blocks);
  size_t combinedSlot = 0;
  for (VariableSlots::const_iterator varslot : orderedSlots) {
    JacobianFactor::ABlock destSlot(this->getA(this->begin() + combinedSlot));
    // Loop over source jacobians
    for (size_t factorI = 0; factorI < jacobians.size(); ++factorI) {
      // Slot in source factor
      const size_t sourceSlot = varslot->second[factorI];
      const DenseIndex sourceRows = jacobians[factorI]->rows();
      if (sourceRows > 0) {
        DenseIndex nextRow = rowOffsets[factorI];
        JacobianFactor::ABlock::RowsBlockXpr destBlock(
            destSlot.middleRows(nextRow, sourceRows));
        // Copy if exists in source factor, otherwise set zero
        if (sourceSlot != VariableSlots::Empty)
          destBlock = jacobians[factorI]->getA(jacobians[factorI]->begin() +
                                               sourceSlot);
        else
          destBlock.setZero();
      }
    }
    ++combinedSlot;
  }
  gttoc(copy_blocks);

  // Copy the RHS vectors and sigmas
  gttic(copy_vectors);
  bool anyConstrained = false;
  std::optional<Vector> sigmas;
  // Loop over source jacobians
  for (size_t factorI = 0; factorI < jacobians.size(); ++factorI) {
    const DenseIndex sourceRows = jacobians[factorI]->rows();
    if (sourceRows > 0) {
      DenseIndex nextRow = rowOffsets[factorI];
      this->getb().segment(nextRow, sourceRows) = jacobians[factorI]->getb();
      if (jacobians[factorI]->get_model()) {
        // If the factor has a noise model and we haven't yet allocated sigmas,
        // allocate it.
        if (!sigmas) sigmas = Vector::Constant(m, 1.0);
        sigmas->segment(nextRow, sourceRows) =
            jacobians[factorI]->get_model()->sigmasRef();
        if (jacobians[factorI]->isConstrained()) anyConstrained = true;
      }
    }
  }
  gttoc(copy_vectors);

  if (sigmas) this->setModel(anyConstrained, *sigmas);
}

/* ************************************************************************* */
// Order variable slots - we maintain the vector of ordered slots, as well as
// keep a list 'unorderedSlots' of any variables discovered that are not in the
// ordering.  Those will then be added after all of the ordered variables.
FastVector<VariableSlots::const_iterator> orderedSlotsHelper(
    const Ordering& ordering, const VariableSlots& variableSlots) {
  gttic(Order_slots);

  FastVector<VariableSlots::const_iterator> orderedSlots;
  orderedSlots.reserve(variableSlots.size());

  // If an ordering is provided, arrange the slots first that ordering
  FastList<VariableSlots::const_iterator> unorderedSlots;
  size_t nOrderingSlotsUsed = 0;
  orderedSlots.resize(ordering.size());
  FastMap<Key, size_t> inverseOrdering = ordering.invert();
  for (VariableSlots::const_iterator item = variableSlots.begin();
       item != variableSlots.end(); ++item) {
    FastMap<Key, size_t>::const_iterator orderingPosition =
        inverseOrdering.find(item->first);
    if (orderingPosition == inverseOrdering.end()) {
      unorderedSlots.push_back(item);
    } else {
      orderedSlots[orderingPosition->second] = item;
      ++nOrderingSlotsUsed;
    }
  }
  if (nOrderingSlotsUsed != ordering.size())
    throw std::invalid_argument(
        "The ordering provided to the JacobianFactor combine constructor\n"
        "contained extra variables that did not appear in the factors to "
        "combine.");
  // Add the remaining slots
  for (VariableSlots::const_iterator item : unorderedSlots) {
    orderedSlots.push_back(item);
  }

  gttoc(Order_slots);

  return orderedSlots;
}

/* ************************************************************************* */
JacobianFactor::JacobianFactor(const GaussianFactorGraph& graph) {
  gttic(JacobianFactor_combine_constructor);

  // Compute VariableSlots if one was not provided
  // Binds reference, does not copy VariableSlots
  const VariableSlots& variableSlots = VariableSlots(graph);

  gttic(Order_slots);
  // Order variable slots - we maintain the vector of ordered slots, as well as
  // keep a list 'unorderedSlots' of any variables discovered that are not in
  // the ordering.  Those will then be added after all of the ordered variables.
  FastVector<VariableSlots::const_iterator> orderedSlots;
  orderedSlots.reserve(variableSlots.size());

  // If no ordering is provided, arrange the slots as they were, which will be
  // sorted numerically since VariableSlots uses a map sorting on Key.
  for (VariableSlots::const_iterator item = variableSlots.begin();
       item != variableSlots.end(); ++item)
    orderedSlots.push_back(item);
  gttoc(Order_slots);

  JacobianFactorHelper(graph, orderedSlots);
}

/* ************************************************************************* */
JacobianFactor::JacobianFactor(const GaussianFactorGraph& graph,
                               const VariableSlots& p_variableSlots) {
  gttic(JacobianFactor_combine_constructor);

  // Binds reference, does not copy VariableSlots
  const VariableSlots& variableSlots = p_variableSlots;

  gttic(Order_slots);
  // Order variable slots - we maintain the vector of ordered slots, as well as
  // keep a list 'unorderedSlots' of any variables discovered that are not in
  // the ordering.  Those will then be added after all of the ordered variables.
  FastVector<VariableSlots::const_iterator> orderedSlots;
  orderedSlots.reserve(variableSlots.size());

  // If no ordering is provided, arrange the slots as they were, which will be
  // sorted numerically since VariableSlots uses a map sorting on Key.
  for (VariableSlots::const_iterator item = variableSlots.begin();
       item != variableSlots.end(); ++item)
    orderedSlots.push_back(item);
  gttoc(Order_slots);

  JacobianFactorHelper(graph, orderedSlots);
}

/* ************************************************************************* */
JacobianFactor::JacobianFactor(const GaussianFactorGraph& graph,
                               const Ordering& ordering) {
  gttic(JacobianFactor_combine_constructor);

  // Compute VariableSlots if one was not provided
  // Binds reference, does not copy VariableSlots
  const VariableSlots& variableSlots = VariableSlots(graph);

  // Order variable slots
  FastVector<VariableSlots::const_iterator> orderedSlots =
      orderedSlotsHelper(ordering, variableSlots);

  JacobianFactorHelper(graph, orderedSlots);
}

/* ************************************************************************* */
JacobianFactor::JacobianFactor(const GaussianFactorGraph& graph,
                               const Ordering& ordering,
                               const VariableSlots& p_variableSlots) {
  gttic(JacobianFactor_combine_constructor);

  // Order variable slots
  FastVector<VariableSlots::const_iterator> orderedSlots =
      orderedSlotsHelper(ordering, p_variableSlots);

  JacobianFactorHelper(graph, orderedSlots);
}

/* ************************************************************************* */
void JacobianFactor::print(const string& s,
                           const KeyFormatter& formatter) const {
  if (!s.empty()) cout << s << "\n";
  for (const_iterator key = begin(); key != end(); ++key) {
    cout << "  A[" << formatter(*key) << "] = ";
    cout << getA(key).format(matlabFormat()) << endl;
  }
  cout << formatMatrixIndented("  b = ", getb(), true) << "\n";
  if (model_)
    model_->print("  Noise model: ");
  else
    cout << "  No noise model" << endl;
}

/* ************************************************************************* */
// Check if two linear factors are equal
bool JacobianFactor::equals(const GaussianFactor& f_, double tol) const {
  static const bool verbose = false;
  if (!dynamic_cast<const JacobianFactor*>(&f_)) {
    if (verbose) cout << "JacobianFactor::equals: Incorrect type" << endl;
    return false;
  } else {
    const JacobianFactor& f(static_cast<const JacobianFactor&>(f_));

    // Check keys
    if (keys() != f.keys()) {
      if (verbose) cout << "JacobianFactor::equals: keys do not match" << endl;
      return false;
    }

    // Check noise model
    if ((model_ && !f.model_) || (!model_ && f.model_)) {
      if (verbose)
        cout << "JacobianFactor::equals: noise model mismatch" << endl;
      return false;
    }
    if (model_ && f.model_ && !model_->equals(*f.model_, tol)) {
      if (verbose)
        cout << "JacobianFactor::equals: noise modesl are not equal" << endl;
      return false;
    }

    // Check matrix sizes
    if (!(Ab_.rows() == f.Ab_.rows() && Ab_.cols() == f.Ab_.cols())) {
      if (verbose)
        cout << "JacobianFactor::equals: augmented size mismatch" << endl;
      return false;
    }

    // Check matrix contents
    constABlock Ab1(Ab_.range(0, Ab_.nBlocks()));
    constABlock Ab2(f.Ab_.range(0, f.Ab_.nBlocks()));
    for (size_t row = 0; row < (size_t)Ab1.rows(); ++row)
      if (!equal_with_abs_tol(Ab1.row(row), Ab2.row(row), tol) &&
          !equal_with_abs_tol(-Ab1.row(row), Ab2.row(row), tol)) {
        if (verbose)
          cout << "JacobianFactor::equals: matrix mismatch at row " << row
               << endl;
        return false;
      }

    return true;
  }
}

/* ************************************************************************* */
Vector JacobianFactor::unweighted_error(const VectorValues& c) const {
  const DenseIndex totalDim = c.totalDim(keys_);
  Vector w(totalDim + 1);
  c.fillVector(keys_, w);
  w(totalDim) = -1.0;
  // Fast path when the active view is the full matrix (no row/column offsets).
  if (Ab_.firstBlock() == 0 && Ab_.rowStart() == 0 &&
      Ab_.rowEnd() == Ab_.matrix().rows()) {
    return Ab_.matrix() * w;
  }
  // Fallback that respects firstBlock/rowStart/rowEnd for subviews.
  return Ab_.full() * w;
}

/* ************************************************************************* */
Vector JacobianFactor::error_vector(const VectorValues& c) const {
  Vector e = unweighted_error(c);
  if (model_) model_->whitenInPlace(e);
  return e;
}

/* ************************************************************************* */
double JacobianFactor::error(const VectorValues& c) const {
  Vector e = unweighted_error(c);
  // Use the noise model distance function to get the correct error if
  // available.
  if (model_) return 0.5 * model_->squaredMahalanobisDistance(e);
  return 0.5 * e.dot(e);
}

/* ************************************************************************* */
double JacobianFactor::deltaError(const VectorValues& c, double* oldError,
                                  double* newError) const {
  const Vector e = unweighted_error(c);
  const Vector b = getb();
  double oldValue =
      model_ ? 0.5 * model_->squaredMahalanobisDistance(b) : 0.5 * b.dot(b);
  double newValue =
      model_ ? 0.5 * model_->squaredMahalanobisDistance(e) : 0.5 * e.dot(e);
  if (oldError) *oldError = oldValue;
  if (newError) *newError = newValue;
  return oldValue - newValue;
}

/* ************************************************************************* */
Matrix JacobianFactor::augmentedInformation() const {
  if (model_) {
    Matrix Ab = Ab_.full();
    if (model_->isConstrained()) {
      auto constrained =
          std::static_pointer_cast<noiseModel::Constrained>(model_);
      return constrained->informationFromA(Ab);
    }
    model_->WhitenInPlace(Ab);
    return Ab.transpose() * Ab;
  } else {
    return Ab_.full().transpose() * Ab_.full();
  }
}

/* ************************************************************************* */
Matrix JacobianFactor::information() const {
  if (model_) {
    Matrix A = this->getA();
    if (model_->isConstrained()) {
      auto constrained =
          std::static_pointer_cast<noiseModel::Constrained>(model_);
      return constrained->informationFromA(A);
    }
    model_->WhitenInPlace(A);
    return A.transpose() * A;
  } else {
    return this->getA().transpose() * this->getA();
  }
}

/* ************************************************************************* */
void JacobianFactor::hessianDiagonalAdd(VectorValues& d) const {
  // Structural Bayes-tree orphan wrappers have keys but no matrix blocks.
  // Real zero-row factors still define variable dimensions and zero diagonals.
  if (rows() == 0 && Ab_.nBlocks() != static_cast<DenseIndex>(size() + 1))
    return;
  for (size_t pos = 0; pos < size(); ++pos) {
    Key j = keys_[pos];
    size_t nj = Ab_(pos).cols();
    auto result = d.emplace(j, nj);

    Vector& dj = result.first->second;

    for (size_t k = 0; k < nj; ++k) {
      Eigen::Ref<const Vector> column_k = Ab_(pos).col(k);
      if (model_) {
        Vector column_k_copy = column_k;
        model_->whitenInPlace(column_k_copy);
        if (!result.second)
          dj(k) += dot(column_k_copy, column_k_copy);
        else
          dj(k) = dot(column_k_copy, column_k_copy);
      } else {
        if (!result.second)
          dj(k) += dot(column_k, column_k);
        else
          dj(k) = dot(column_k, column_k);
      }
    }
  }
}

/* ************************************************************************* */
// Raw memory access version should be called in Regular Factors only currently
void JacobianFactor::hessianDiagonal(double* d) const {
  throw std::runtime_error(
      "JacobianFactor::hessianDiagonal raw memory access is allowed for "
      "Regular Factors only");
}

/* ************************************************************************* */
map<Key, Matrix> JacobianFactor::hessianBlockDiagonal() const {
  map<Key, Matrix> blocks;
  for (size_t pos = 0; pos < size(); ++pos) {
    Key j = keys_[pos];
    Matrix Aj = Ab_(pos);
    if (model_) Aj = model_->Whiten(Aj);
    blocks.emplace(j, Aj.transpose() * Aj);
  }
  return blocks;
}

/* ************************************************************************* */
void JacobianFactor::updateHessian(const KeyVector& infoKeys,
                                   SymmetricBlockMatrix* info) const {
  gttic(updateHessian_JacobianFactor);

  if (rows() == 0) return;

  // Whiten the factor if it has a noise model
  const SharedDiagonal& model = get_model();
  if (model && !model->isUnit()) {
    if (model->isConstrained())
      throw invalid_argument(
          "JacobianFactor::updateHessian: cannot update information with "
          "constrained noise model");
    JacobianFactor whitenedFactor = whiten();
    whitenedFactor.updateHessian(infoKeys, info);
  } else {
    // Ab_ is the augmented Jacobian matrix A, and we perform I += A'*A below
    DenseIndex n = Ab_.nBlocks() - 1, N = info->nBlocks() - 1;

    // Pre-calculate slots
    vector<DenseIndex> slots(n + 1);
    for (DenseIndex j = 0; j < n; ++j) slots[j] = Slot(infoKeys, keys_[j]);
    slots[n] = N;

    // Apply updates to the upper triangle
    // Loop over blocks of A, including RHS with j==n
    for (DenseIndex j = 0; j <= n; ++j) {
      Eigen::Block<const Matrix> Ab_j = Ab_(j);
      const DenseIndex J = slots[j];
      // Fill off-diagonal blocks with Ai'*Aj
      for (DenseIndex i = 0; i < j; ++i) {
        const DenseIndex I = slots[i];
        info->updateOffDiagonalBlock(I, J, Ab_(i).transpose() * Ab_j);
      }
      // Fill diagonal block with Aj'*Aj
      info->diagonalBlock(J).rankUpdate(Ab_j.transpose());
    }
  }
}

/* ************************************************************************* */
static void whitenedUpdateHessian(SymmetricBlockMatrix* info,
                                  std::vector<DenseIndex> slots,
                                  const VerticalBlockMatrix& Ab_,
                                  DenseIndex beginCol, DenseIndex endCol) {
  const DenseIndex n = Ab_.nBlocks() - 1;
  const internal::BlockColumnRange ownsColumn{beginCol, endCol};

  for (DenseIndex j = 0; j <= n; ++j) {
    const DenseIndex J = slots[j];
    Eigen::Block<const Matrix> Ab_j = Ab_(j);

    // Update diagonal block if J is in range
    if (ownsColumn(J)) {
      info->diagonalBlock(J).rankUpdate(Ab_j.transpose());
    }

    // Fill off-diagonal blocks with Ai'*Aj where column max(I, J) is in range
    for (DenseIndex i = 0; i < j; ++i) {
      const DenseIndex I = slots[i];

      // The physical column index in the symmetric matrix is max(I, J)
      if (ownsColumn.owns(I, J)) {
        // Pass original indices - updateOffDiagonalBlock handles swapping
        // internally
        info->updateOffDiagonalBlock(I, J, Ab_(i).transpose() * Ab_j);
      }
    }
  }
}

void JacobianFactor::updateHessian(const KeyVector& infoKeys,
                                   SymmetricBlockMatrix* info,
                                   DenseIndex beginCol,
                                   DenseIndex endCol) const {
  if (rows() == 0) return;

  // Ab_ is the augmented Jacobian matrix A, and we perform I += A'*A below.
  DenseIndex n = Ab_.nBlocks() - 1;

  // Pre-calculate slots
  vector<DenseIndex> slots;
  slots.reserve(n + 1);
  bool foundCol = false;
  for (DenseIndex j = 0; j < n; ++j) {
    slots.push_back(Slot(infoKeys, keys_[j]));
    if (slots[j] >= beginCol && slots[j] < endCol) {
      foundCol = true;
    }
  }
  slots.push_back(info->nBlocks() - 1);
  if (slots[n] >= beginCol && slots[n] < endCol) {
    foundCol = true;
  }
  if (!foundCol) return;

  // Whiten the factor if it has a noise model
  const SharedDiagonal& model = get_model();
  if (model && !model->isUnit()) {
    if (model->isConstrained())
      throw invalid_argument(
          "JacobianFactor::updateHessian: cannot update information with "
          "constrained noise model");
    JacobianFactor whitenedFactor = whiten();
    whitenedUpdateHessian(info, std::move(slots), whitenedFactor.Ab_, beginCol,
                          endCol);
  } else {
    whitenedUpdateHessian(info, std::move(slots), Ab_, beginCol, endCol);
  }
}

/* ************************************************************************* */
Vector JacobianFactor::operator*(const VectorValues& x) const {
  Vector Ax(Ab_.rows());
  Ax.setZero();
  if (empty()) return Ax;

  // Just iterate over all A matrices and multiply in correct config part
  for (size_t pos = 0; pos < size(); ++pos) {
    // http://eigen.tuxfamily.org/dox/TopicWritingEfficientProductExpression.html
    Ax.noalias() += Ab_(pos) * x[keys_[pos]];
  }

  if (model_) model_->whitenInPlace(Ax);
  return Ax;
}

/* ************************************************************************* */
void JacobianFactor::transposeMultiplyAdd(double alpha, const Vector& e,
                                          VectorValues& x) const {
  Vector E(e.size());
  E.noalias() = alpha * e;
  if (model_) model_->whitenInPlace(E);
  // Just iterate over all A matrices and insert Ai^e into VectorValues
  for (size_t pos = 0; pos < size(); ++pos) {
    const Key j = keys_[pos];
    // To avoid another malloc if key exists, we explicitly check
    auto it = x.find(j);
    if (it != x.end()) {
      // http://eigen.tuxfamily.org/dox/TopicWritingEfficientProductExpression.html
      it->second.noalias() += Ab_(pos).transpose() * E;
    } else {
      x.emplace(j, Ab_(pos).transpose() * E);
    }
  }
}

/* ************************************************************************* */
void JacobianFactor::multiplyHessianAdd(double alpha, const VectorValues& x,
                                        VectorValues& y) const {
  Vector Ax = (*this) * x;
  transposeMultiplyAdd(alpha, Ax, y);
}

/* ************************************************************************* */
/** Raw memory access version of multiplyHessianAdd y += alpha * A'*A*x
 * Note: this is not assuming a fixed dimension for the variables,
 * but requires the vector accumulatedDims to tell the dimension of
 * each variable: e.g.: x0 has dim 3, x2 has dim 6, x3 has dim 2,
 * then accumulatedDims is [0 3 9 11 13]
 * NOTE: size of accumulatedDims is size of keys + 1!!
 * TODO Frank asks: why is this here if not regular ????
 */
void JacobianFactor::multiplyHessianAdd(
    double alpha, const double* x, double* y,
    const std::vector<size_t>& accumulatedDims) const {
  /// Use Eigen magic to access raw memory
  typedef Eigen::Map<Vector> VectorMap;
  typedef Eigen::Map<const Vector> ConstVectorMap;

  if (empty()) return;
  Vector Ax = Vector::Zero(Ab_.rows());

  /// Just iterate over all A matrices and multiply in correct config part
  /// (looping over keys) E.g.: Jacobian A = [A0 A1 A2] multiplies x = [x0 x1
  /// x2]' Hence: Ax = A0 x0 + A1 x1 + A2 x2 (hence we loop over the keys and
  /// accumulate)
  for (size_t pos = 0; pos < size(); ++pos) {
    size_t offset = accumulatedDims[keys_[pos]];
    size_t dim = accumulatedDims[keys_[pos] + 1] - offset;
    Ax += Ab_(pos) * ConstVectorMap(x + offset, dim);
  }
  /// Deal with noise properly, need to Double* whiten as we are dividing by
  /// variance
  if (model_) {
    model_->whitenInPlace(Ax);
    model_->whitenInPlace(Ax);
  }

  /// multiply with alpha
  Ax *= alpha;

  /// Again iterate over all A matrices and insert Ai^T into y
  for (size_t pos = 0; pos < size(); ++pos) {
    size_t offset = accumulatedDims[keys_[pos]];
    size_t dim = accumulatedDims[keys_[pos] + 1] - offset;
    VectorMap(y + offset, dim) += Ab_(pos).transpose() * Ax;
  }
}

/* ************************************************************************* */
VectorValues JacobianFactor::gradientAtZero() const {
  VectorValues g;
  Vector b = getb();
  // Gradient is really -A'*b / sigma^2
  // transposeMultiplyAdd will divide by sigma once, so we need one more
  if (model_) model_->whitenInPlace(b);
  this->transposeMultiplyAdd(-1.0, b, g);  // g -= A'*b/sigma^2
  return g;
}

/* ************************************************************************* */
// Raw memory access version should be called in Regular Factors only currently
void JacobianFactor::gradientAtZero(double* d) const {
  throw std::runtime_error(
      "JacobianFactor::gradientAtZero raw memory access is allowed for Regular "
      "Factors only");
}

/* ************************************************************************* */
Vector JacobianFactor::gradient(Key key, const VectorValues& x) const {
  const Factor::const_iterator it = find(key);
  if (it == end())
    throw std::invalid_argument("JacobianFactor::gradient: key not found");

  // Compute A*x - b (unwhitened residual)
  Vector e = -getb();
  for (size_t pos = 0; pos < size(); ++pos)
    e.noalias() += Ab_(pos) * x.at(keys_[pos]);

  // gradient_k = A_k^T * Sigma^{-1} * e = (R*A_k)^T * (R*e)
  if (model_) {
    model_->whitenInPlace(e);
    Matrix Ak = Ab_(it - begin());
    model_->WhitenInPlace(Ak);
    return Ak.transpose() * e;
  }
  return Ab_(it - begin()).transpose() * e;
}

/* ************************************************************************* */
pair<Matrix, Vector> JacobianFactor::jacobian() const {
  pair<Matrix, Vector> result = jacobianUnweighted();
  // divide in sigma so error is indeed 0.5*|Ax-b|
  if (model_) model_->WhitenSystem(result.first, result.second);
  return result;
}

/* ************************************************************************* */
pair<Matrix, Vector> JacobianFactor::jacobianUnweighted() const {
  Matrix A(Ab_.range(0, size()));
  Vector b(getb());
  return make_pair(A, b);
}

/* ************************************************************************* */
Matrix JacobianFactor::augmentedJacobian() const {
  Matrix Ab = augmentedJacobianUnweighted();
  if (model_) model_->WhitenInPlace(Ab);
  return Ab;
}

/* ************************************************************************* */
Matrix JacobianFactor::augmentedJacobianUnweighted() const {
  return Ab_.range(0, Ab_.nBlocks());
}

/* ************************************************************************* */
JacobianFactor JacobianFactor::whiten() const {
  JacobianFactor result(*this);
  if (model_) {
    result.model_->WhitenInPlace(result.Ab_.full());
    result.model_ = SharedDiagonal();
  }
  return result;
}

/* ************************************************************************* */
GaussianFactor::shared_ptr JacobianFactor::negate() const {
  HessianFactor hessian(*this);
  return hessian.negate();
}

/* ************************************************************************* */
std::pair<GaussianConditional::shared_ptr, JacobianFactor::shared_ptr>
JacobianFactor::eliminate(const Ordering& keys) {
  GaussianFactorGraph graph;
  graph.add(*this);
  return EliminateQR(graph, keys);
}

/* ************************************************************************* */
void JacobianFactor::setModel(bool anyConstrained, const Vector& sigmas) {
  if ((size_t)sigmas.size() != this->rows())
    throw InvalidNoiseModel(this->rows(), sigmas.size());
  if (anyConstrained)
    model_ = noiseModel::Constrained::MixedSigmas(sigmas);
  else
    model_ = noiseModel::Diagonal::Sigmas(sigmas);
}

/* ************************************************************************* */
std::pair<GaussianConditional::shared_ptr, JacobianFactor::shared_ptr>
EliminateQR(const GaussianFactorGraph& factors, const Ordering& keys) {
  gttic(EliminateQR);
  // Combine and sort variable blocks in elimination order
  JacobianFactor::shared_ptr jointFactor;
  try {
    jointFactor = std::make_shared<JacobianFactor>(factors, keys);
  } catch (std::invalid_argument&) {
    throw InvalidDenseElimination(
        "EliminateQR was called with a request to eliminate variables that are "
        "not\n"
        "involved in the provided factors.");
  }

  // Preserve incoming whitened column scales for unconstrained frontal pivots.
  Vector referenceDiagonal;
  if (!jointFactor->isConstrained() && !keys.empty())
    referenceDiagonal = jointFactor->hessianDiagonal().vector(keys);

  // Do dense elimination
  // The following QR variants eliminate to fully triangular or trapezoidal
  SharedDiagonal noiseModel;
  VerticalBlockMatrix& Ab = jointFactor->Ab_;
  if (jointFactor->model_) {
    // The noiseModel QR can, in the case of constraints, yield a "staggered" QR
    // where some rows have more leading zeros than in an upper triangular
    // matrix. In either case, QR will put zeros below the "diagonal".
    jointFactor->model_ = jointFactor->model_->QR(Ab.matrix());
  } else {
    // The inplace variant will have no valid rows anymore below m==n
    // and only entries above the diagonal are valid.
    inplace_QR(Ab.matrix());
    size_t m = Ab.rows(), n = Ab.cols() - 1;
    size_t maxRank = min(m, n);
    jointFactor->model_ = noiseModel::Unit::Create(maxRank);
  }

  // Split elimination result into conditional and remaining factor
  GaussianConditional::shared_ptr conditional =  //
      jointFactor->splitConditional(keys.size());

  // Local roundoff safeguard, not a rank-revealing decomposition.
  constexpr double tolerance =
      internal::CholeskyCheck::qrMinimumNormalizedPivot;
  for (Eigen::Index i = 0; i < referenceDiagonal.size(); ++i) {
    const double columnNorm = std::sqrt(referenceDiagonal(i));
    const double pivot = std::abs(conditional->R()(i, i));
    if (!(columnNorm > 0.0) || !std::isfinite(columnNorm) ||
        !std::isfinite(pivot) || pivot / columnNorm <= tolerance)
      throw IndeterminateSystemException(keys.front());
  }

  return make_pair(conditional, jointFactor);
}

/* ************************************************************************* */
GaussianConditional::shared_ptr JacobianFactor::splitConditional(
    size_t nrFrontals) {
  gttic(JacobianFactor_splitConditional);

  if (!model_) {
    throw std::invalid_argument(
        "JacobianFactor::splitConditional cannot be  given a nullptr noise "
        "model");
  }

  if (nrFrontals > size()) {
    throw std::invalid_argument(
        "JacobianFactor::splitConditional was requested to split off more "
        "variables than exist.");
  }

  // Convert nr of keys to number of scalar columns
  DenseIndex frontalDim = Ab_.range(0, nrFrontals).cols();

  // Check that the noise model has at least this dimension
  // If this is *not* the case, we do not have enough information on the frontal
  // variables.
  if ((DenseIndex)model_->dim() < frontalDim)
    throw IndeterminateSystemException(this->keys().front());

  // Restrict the matrix to be in the first nrFrontals variables and create the
  // conditional
  const DenseIndex originalRowEnd = Ab_.rowEnd();
  Ab_.rowEnd() = Ab_.rowStart() + frontalDim;
  SharedDiagonal conditionalNoiseModel;
  conditionalNoiseModel = noiseModel::Diagonal::Sigmas(
      model_->sigmasRef().segment(Ab_.rowStart(), Ab_.rows()));
  // Copy only the active conditional rows and blocks.
  auto compact = VerticalBlockMatrix::LikeActiveViewOf(Ab_);
  compact.full() = Ab_.full();
  GaussianConditional::shared_ptr conditional =
      std::make_shared<GaussianConditional>(
          Base::keys_, nrFrontals, std::move(compact), conditionalNoiseModel);

  const DenseIndex maxRemainingRows =
      std::min(Ab_.cols(), originalRowEnd) - Ab_.rowStart() - frontalDim;
  const DenseIndex remainingRows =
      std::min(model_->sigmasRef().size() - frontalDim, maxRemainingRows);
  Ab_.rowStart() += frontalDim;
  Ab_.rowEnd() = Ab_.rowStart() + remainingRows;
  Ab_.firstBlock() += nrFrontals;

  // Take lower-right block of Ab to get the new factor
  keys_.erase(begin(), begin() + nrFrontals);
  // Set sigmas with the right model
  if (model_->isConstrained())
    model_ = noiseModel::Constrained::MixedSigmas(
        model_->sigmasRef().tail(remainingRows));
  else
    model_ =
        noiseModel::Diagonal::Sigmas(model_->sigmasRef().tail(remainingRows));
  assert(model_->dim() == (size_t)Ab_.rows());

  return conditional;
}

}  // namespace gtsam
