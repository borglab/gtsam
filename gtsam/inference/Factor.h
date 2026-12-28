/* ----------------------------------------------------------------------------

 * GTSAM Copyright 2010, Georgia Tech Research Corporation,
 * Atlanta, Georgia 30332-0415
 * All Rights Reserved
 * Authors: Frank Dellaert, et al. (see THANKS for the full author list)

 * See LICENSE for the license information

 * -------------------------------------------------------------------------- */

/**
 * @file    Factor.h
 * @brief   The base class for all factors
 * @author  Kai Ni
 * @author  Frank Dellaert
 * @author  Richard Roberts
 */

// \callgraph

#pragma once

#include <gtsam/base/FastVector.h>
#include <gtsam/base/types.h>
#include <gtsam/inference/Key.h>

#if GTSAM_ENABLE_BOOST_SERIALIZATION
#include <Eigen/Core>
#include <boost/serialization/extended_type_info_typeid.hpp>
#include <boost/serialization/nvp.hpp>
#include <boost/serialization/type_info_implementation.hpp>
#include <boost/serialization/void_cast.hpp>
#endif

#include <algorithm>
#include <memory>
#include <typeinfo>

namespace gtsam {

  /// Define collection types:
  typedef FastVector<FactorIndex> FactorIndices;
  typedef FastSet<FactorIndex> FactorIndexSet;

  class HybridValues; // forward declaration of a Value type for error.

#if GTSAM_ENABLE_BOOST_SERIALIZATION
  namespace internal {
  /// Makes archives of FACTOR pointers use Factor::archivedType().
  template <class FACTOR>
  struct FactorTypeInfo
      : boost::serialization::extended_type_info_typeid<FACTOR> {
    // Boost also asks the type itself for its only object. Without this, the
    // base class would answer with a second one.
    static const FactorTypeInfo& get_const_instance() {
      return boost::serialization::singleton<
          FactorTypeInfo>::get_const_instance();
    }

    const boost::serialization::extended_type_info*
    get_derived_extended_type_info(const FACTOR& factor) const {
      // Boost also knows types that some code only archives by value. It can
      // save one through this pointer only if it knows how to cast to it.
      const auto* type = this->get_extended_type_info(typeid(factor));
      const bool registered =
          type && boost::serialization::void_downcast(*type, *this, &factor);
      return registered ? type
                        : this->get_extended_type_info(factor.archivedType());
    }
  };
  }  // namespace internal
#endif

  /**
   * This is the base class for all factor types, as well as conditionals, 
   * which are implemented as specialized factors.  This class does not store any
   * data other than its keys.  Derived classes store data such as matrices and
   * probability tables.
   *
   * The `error` method is used to evaluate the factor, and is the only method
   * that is required to be implemented in derived classes, although it has a 
   * default implementation that throws an exception.
   * 
   * There are five broad classes of factors that derive from Factor:
   *
   * - \b Nonlinear factors, such as \class NonlinearFactor and \class NoiseModelFactor, which
   *   represent a nonlinear likelihood function over a set of variables.
   * - \b Gaussian factors, such as \class JacobianFactor and \class HessianFactor, which
   *   represent a Gaussian likelihood over a set of variables.
   * - \b Discrete factors, such as \class DiscreteFactor and \class DecisionTreeFactor, which
   *   represent a discrete distribution over a set of variables.
   * - \b Hybrid factors, such as \class HybridFactor, which represent a mixture of
   *   Gaussian and discrete distributions over a set of variables.
   * - \b Symbolic factors, used to represent a graph structure, such as
   *   \class SymbolicFactor, only used for symbolic elimination etc.
   *
   * Note that derived classes must also redefine the `This` and `shared_ptr`
   * typedefs. See JacobianFactor, etc. for examples.
   * 
   * \nosubgrouping
   */
  class GTSAM_EXPORT Factor
  {

  private:
    // These typedefs are private because they must be overridden in derived classes.
    typedef Factor This; ///< This class
    typedef std::shared_ptr<Factor> shared_ptr; ///< A shared_ptr to this class.

  public:
    /// Iterator over keys
    typedef KeyVector::iterator iterator;

    /// Const iterator over keys
    typedef KeyVector::const_iterator const_iterator;

  protected:

    /// The keys involved in this factor
    KeyVector keys_;

    /// @name Standard Constructors
    /// @{

    /** Default constructor for I/O */
    Factor() {}

    /** Construct factor from container of keys.  This constructor is used internally from derived factor
    *  constructors, either from a container of keys or from a boost::assign::list_of. */
    template<typename CONTAINER>
    explicit Factor(const CONTAINER& keys) : keys_(keys.begin(), keys.end()) {}

    /** Construct factor from iterator keys.  This constructor may be used internally from derived
    *  factor constructors, although our code currently does not use this. */
    template<typename ITERATOR>
    Factor(ITERATOR first, ITERATOR last) : keys_(first, last) {}

    /** Construct factor from container of keys.  This is called internally from derived factor static
    *  factor methods, as a workaround for not being able to call the protected constructors above. */
    template<typename CONTAINER>
    static Factor FromKeys(const CONTAINER& keys) {
      return Factor(keys.begin(), keys.end()); }

    /** Construct factor from iterator keys.  This is called internally from derived factor static
    *  factor methods, as a workaround for not being able to call the protected constructors above. */
    template<typename ITERATOR>
    static Factor FromIterators(ITERATOR first, ITERATOR last) {
      return Factor(first, last); }

    /// @}

  public:
   /// Default destructor
   // public since it is required for boost serialization and static methods.
   // virtual since it is public.
   // http://isocpp.github.io/CppCoreGuidelines/CppCoreGuidelines#Rc-dtor-virtual
   virtual ~Factor() = default;

#if GTSAM_ENABLE_BOOST_SERIALIZATION
   /// @name Memory
   /// @{

   /// Allocate memory that is aligned for all Eigen types, because Boost loads
   /// factors with them, such as PriorFactor<SO4>.
   static void* operator new(std::size_t size) {
     return internal::AlignedMemory<EIGEN_MAX_ALIGN_BYTES>::allocate(size);
   }

   /// New expressions use this one for factors that need more alignment.
   static void* operator new(std::size_t size, std::align_val_t alignment) {
     return ::operator new(size, alignment);
   }

   /// Release memory from operator new(size).
   static void operator delete(void* memory) {
     internal::AlignedMemory<EIGEN_MAX_ALIGN_BYTES>::release(memory);
   }

   /// Release the memory of factors that need more alignment.
   static void operator delete(void* memory, std::align_val_t alignment) {
     ::operator delete(memory, alignment);
   }

   /// @}
#endif

   /// @name Standard Interface
   /// @{

   /// Whether the factor is empty (involves zero variables).
   bool empty() const { return keys_.empty(); }

   /// First key
   Key front() const { return keys_.front(); }

   /// Last key
   Key back() const { return keys_.back(); }

   /// find
   const_iterator find(Key key) const { return std::find(begin(), end(), key); }

   /// Access the factor's involved variable keys
   const KeyVector& keys() const { return keys_; }

   /** Iterator at beginning of involved variable keys */
   const_iterator begin() const { return keys_.begin(); }

   /** Iterator at end of involved variable keys */
   const_iterator end() const { return keys_.end(); }

  /**
   * All factor types need to implement an error function.
   * In factor graphs, this is the negative log-likelihood.
   */
  virtual double error(const HybridValues& hybridValues) const;

   /**
    * @return the number of variables involved in this factor
    */
   size_t size() const { return keys_.size(); }

   /// @}

   /// @name Testable
   /// @{

   /// print
   virtual void print(
       const std::string& s = "Factor",
       const KeyFormatter& formatter = DefaultKeyFormatter) const;

   /// print only keys
   virtual void printKeys(
       const std::string& s = "Factor",
       const KeyFormatter& formatter = DefaultKeyFormatter) const;

    /// check equality
    bool equals(const This& other, double tol = 1e-9) const;

    /// @}
    /// @name Advanced Interface
    /// @{

    /** @return keys involved in this factor */
    KeyVector& keys() { return keys_; }

    /** Iterator at beginning of involved variable keys */
    iterator begin() { return keys_.begin(); }

    /** Iterator at end of involved variable keys */
    iterator end() { return keys_.end(); }

    /// @}

  private:
#if GTSAM_ENABLE_BOOST_SERIALIZATION
    /// @name Serialization
    /// @{
    /** Serialization function */
    friend class boost::serialization::access;
    template<class Archive>
    void serialize(Archive & ar, const unsigned int /*version*/) {
      ar & BOOST_SERIALIZATION_NVP(keys_);
    }

    /**
     * The type under which archives store this factor if its own type is not
     * registered. A class that adds no data to its base class returns the type
     * of that class, but only for its own objects, as derived classes may add
     * data.
     */
    virtual const std::type_info& archivedType() const { return typeid(*this); }
    template <class FACTOR>
    friend struct internal::FactorTypeInfo;
#endif

    /// @}

  };

} // \namespace gtsam

#if GTSAM_ENABLE_BOOST_SERIALIZATION
BOOST_CLASS_TYPE_INFO(gtsam::Factor,
                      gtsam::internal::FactorTypeInfo<gtsam::Factor>)
#endif
