#!/usr/bin/env python3
"""
GTSAM Copyright 2010-2020, Georgia Tech Research Corporation,
Atlanta, Georgia 30332-0415
All Rights Reserved

See LICENSE for the license information

Code generator for wrapping a C++ module with Pybind11
Author: Duy Nguyen Ta, Fan Jiang, Matthew Sklar, Varun Agrawal, and Frank Dellaert
"""

# pylint: disable=too-many-arguments, too-many-instance-attributes, no-self-use, no-else-return, too-many-arguments, unused-format-string-argument, line-too-long, consider-using-f-string

import json
import keyword
import re
from pathlib import Path
from typing import List

import gtwrap.interface_parser as parser
import gtwrap.template_instantiator as instantiator
from gtwrap.interface_parser.function import ArgumentList
from gtwrap.interface_parser.tokens import BASIC_TYPE_NAMES
from gtwrap.xml_parser.xml_parser import XMLDocParser


class PybindWrapper:
    """
    Class to generate binding code for Pybind11 specifically.
    """

    ARG_POLICY_SUPPORT = """
#include <type_traits>

namespace gtwrap {
namespace internal {

template <typename T>
struct PyArgPolicy {
  static pybind11::arg make(const char* name) { return pybind11::arg(name); }
};

template <typename T>
pybind11::arg py_arg(const char* name) {
  return PyArgPolicy<typename std::decay<T>::type>::make(name);
}

}  // namespace internal
}  // namespace gtwrap
"""

    CONTAINER_SUPPORT = """
#include <algorithm>
#include <iterator>
#include <stdexcept>

namespace gtwrap {
namespace internal {

// Most containers know their size. The others have to count.
template <typename Container>
auto container_size(Container& container, int) -> decltype(container.size()) {
  return container.size();
}

template <typename Container>
size_t container_size(Container& container, long) {
  return std::distance(container.begin(), container.end());
}

// Sets and maps have their own find(), which is faster than std::find().
template <typename Container, typename Key>
auto container_contains(Container& container, const Key& key, int)
    -> decltype(container.find(key) != container.end()) {
  return container.find(key) != container.end();
}

template <typename Container, typename Key>
bool container_contains(Container& container, const Key& key, long) {
  return std::find(container.begin(), container.end(), key) != container.end();
}

// Python counts negative indices from the end.
inline size_t container_index(pybind11::ssize_t index, size_t size) {
  if (index < 0) index += static_cast<pybind11::ssize_t>(size);
  if (index < 0 || static_cast<size_t>(index) >= size) {
    throw pybind11::index_error("index out of range");
  }
  return static_cast<size_t>(index);
}

// This copy stays valid if the container changes. Because it's const, pybind11
// makes an array read-only. Otherwise, a change of it would get lost silently.
template <typename Element>
const Element container_element(const Element& element) {
  return element;
}

// Python's iterator for sequences calls __getitem__. Unlike a C++ iterator, it
// stays valid if the loop changes the container.
template <typename Container>
auto container_iterator(pybind11::handle self)
    -> decltype(pybind11::make_iterator(std::declval<Container&>())) {
  using Iterator =
      decltype(pybind11::make_iterator(std::declval<Container&>()));
  return pybind11::reinterpret_steal<Iterator>(PySeqIter_New(self.ptr()));
}

}  // namespace internal
}  // namespace gtwrap
"""

    VARIABLE_BINDING_SUPPORT = """
#include <pybind11/functional.h>

namespace gtwrap {
namespace internal {

// Let C++ resolve aliases rather than guessing callable types in the parser.
template <typename T>
void bind_variable(pybind11::module_& module, const char* name, const T& value) {
  module.attr(name) = value;
}

template <typename Return, typename... Args>
void bind_variable(pybind11::module_& module, const char* name,
                   const std::function<Return(Args...)>& value) {
  if (!value) {
    module.attr(name) = pybind11::none();
  } else if (auto target = value.template target<Return (*)(Args...)>()) {
    // Preserve pybind11's direct C++ callback path for function pointers.
    module.def(name, *target);
  } else {
    module.def(name, value);
  }
}

}  // namespace internal
}  // namespace gtwrap
"""

    INHERITED_PICKLE_SUPPORT = """
namespace gtwrap {
namespace internal {

// A class without serialize() inherits the pickling of its base. That would
// only save the base, and pybind11 ends the process when it is restored.
inline void disable_inherited_pickle(pybind11::handle module,
                                     const char* class_name) {
  const pybind11::object cls = module.attr(class_name);
  if (!pybind11::hasattr(cls, "__setstate__")) return;
  const pybind11::cpp_function error(
      [](pybind11::handle self, const pybind11::args&) {
        throw pybind11::type_error(std::string("cannot pickle '") +
                                   Py_TYPE(self.ptr())->tp_name + "' object");
      },
      pybind11::name("__getstate__"), pybind11::is_method(cls));
  cls.attr("__getstate__") = error;
  cls.attr("__setstate__") = error;
}

}  // namespace internal
}  // namespace gtwrap
"""

    def __init__(self,
                 module_name,
                 top_module_namespaces='',
                 use_boost_serialization=False,
                 ignore_classes=(),
                 module_template="",
                 xml_source="",
                 boost_export_namespace=None):
        self.module_name = module_name
        self.top_module_namespaces = top_module_namespaces
        self.use_boost_serialization = use_boost_serialization
        self.ignore_classes = ignore_classes
        self._serializing_classes = []
        if boost_export_namespace is not None:
            if not use_boost_serialization:
                raise ValueError("Boost exports require serialization enabled")
            if not re.fullmatch(r"\w+(?:::\w+)*", boost_export_namespace):
                raise ValueError("Expected a C++ namespace such as example::models")
        self.boost_export_namespace = boost_export_namespace
        self.boost_headers = {}
        self.module_template = module_template
        self.python_keywords = keyword.kwlist
        self.xml_source = xml_source
        self.xml_parser = XMLDocParser()

        # amount of indentation to add before each function/method declaration.
        self.method_indent = '\n' + (' ' * 8)

        # Special methods which are leveraged by ipython/jupyter notebooks
        self._ipython_special_methods = [
            "svg", "png", "jpeg", "html", "javascript", "markdown", "latex"
        ]

    def _python_name(self, name):
        """Add an underscore to a name that Python code couldn't write."""
        return name + "_" if name in self.python_keywords else name

    def _py_args_names(self, args):
        """Set the argument names in Pybind11 format."""
        names = args.names()
        if names:
            py_args = []
            for arg in args.list():
                if arg.default is not None:
                    default = ' = {arg.default}'.format(arg=arg)
                else:
                    default = ''
                argument = (
                    'gtwrap::internal::py_arg<{ctype}>("{name}"){default}'
                ).format(ctype=arg.ctype.to_cpp(),
                         name=self._python_name(arg.name),
                         default='{0}'.format(default))
                py_args.append(argument)
            return ", " + ", ".join(py_args)
        else:
            return ''

    def _method_args_signature(self, args: ArgumentList):
        """Generate the argument types and names as per the method signature."""
        cpp_types = args.to_cpp()
        names = args.names()
        types_names = [
            "{} {}".format(ctype, name)
            for ctype, name in zip(cpp_types, names)
        ]

        return ', '.join(types_names)

    @staticmethod
    def _is_static_method(method):
        return isinstance(
            method,
            (parser.StaticMethod, instantiator.InstantiatedStaticMethod))

    @staticmethod
    def _is_specialized_callable(callable_):
        """Return whether the callable is an explicit function-template specialization."""
        instantiated_callables = (instantiator.InstantiatedMethod,
                                  instantiator.InstantiatedStaticMethod,
                                  instantiator.InstantiatedGlobalFunction)
        return (isinstance(callable_, instantiated_callables)
                and bool(callable_.original.template))

    @staticmethod
    def _adapter_return(callable_):
        """
        Explicit return type for an `@pybind_lambda` adapter that returns by
        value: the adapter returns the type declared in the interface rather
        than whatever the C++ callable returns. A deduced return type can be a
        view, such as an Eigen block, which pybind11 exposes without keeping
        its owner alive.

        The return type stays deduced for
        - built-in types, which own their value. Converting `unsigned char` to
          a declared `char` would turn an int into a str in Python.
        - types with a reference anywhere in them. Converting `pair<int, T>` to
          a declared `pair<int, const T&>` would refer to a destroyed `T`.
        """
        declared = callable_.return_type.to_cpp()
        if (not callable_.force_pybind_lambda or declared in BASIC_TYPE_NAMES
                or '&' in declared):
            return ''
        return f' -> {declared}'

    @staticmethod
    def _call_guard(callable_):
        """
        Let other Python threads run during a call of a `@release_gil` callable.
        pybind11 converts the arguments before that, and the result afterwards.
        """
        # This method writes to Python's sys.stdout.
        is_print = (isinstance(callable_, parser.Method)
                    and callable_.name == 'print')
        if not callable_.release_gil or is_print:
            return ''
        return ', py::call_guard<py::gil_scoped_release>()'

    @staticmethod
    def _full_signature_cast(cpp_target,
                             return_type,
                             args,
                             cpp_class=None,
                             is_const=False):
        """Generate a full function or member-function pointer cast."""
        cpp_args = ', '.join(args.to_cpp())
        if cpp_class is None:
            pointer_type = f'{return_type.to_cpp()} (*)({cpp_args})'
        else:
            const_qualifier = ' const' if is_const else ''
            pointer_type = (f'{return_type.to_cpp()} ({cpp_class}::*)'
                            f'({cpp_args}){const_qualifier}')
        return f'static_cast<{pointer_type}>({cpp_target})'

    def _docstring(self, extract, *args):
        """
        Return the last argument of a binding, which sets its docstring.

        Args:
            extract: The method of the XML parser that finds the text.
            args: Its arguments after the XML folder.
        """
        text = extract(self.xml_source, *args) if self.xml_source else ""
        # JSON strings are valid in C++. The escapes of repr() are not, because
        # C++ would read the letters after \xa0 as more digits.
        return f', {json.dumps(text, ensure_ascii=False)}' if text else ""

    def _callable_docstring(self, scope, cpp_name, callable_):
        """Return the docstring argument of a method, function or constructor."""
        return self._docstring(self.xml_parser.extract_docstring, scope,
                               cpp_name, callable_.args.names(),
                               callable_.args.to_cpp(),
                               bool(getattr(callable_, "is_const", False)))

    def wrap_ctors(self, my_class):
        """Wrap the constructors."""
        res = ""
        cpp_class = my_class.to_cpp()
        for ctor in my_class.ctors:
            res += (self.method_indent +
                    '.def(py::init<{args_cpp_types}>(){call_guard}'
                    '{py_args_names})'.format(
                        call_guard=self._call_guard(ctor),
                        args_cpp_types=", ".join(ctor.args.to_cpp()),
                        py_args_names=self._py_args_names(ctor.args) +
                        self._callable_docstring(cpp_class, "", ctor),
                    ))
        return res

    def _wrap_serialization(self, cpp_class):
        """Helper method to add serialize, deserialize and pickle methods to the wrapped class."""
        if not cpp_class in self._serializing_classes:
            self._serializing_classes.append(cpp_class)

        serialize_method = self.method_indent + \
            ".def(\"serialize\", []({class_inst} self){{ return gtsam::serialize(*self); }})".format(class_inst=cpp_class + '*')

        deserialize_method = self.method_indent + \
                    '.def("deserialize", []({class_inst} self, string serialized)' \
                    '{{ gtsam::deserialize(serialized, *self); }}, py::arg("serialized"))' \
                    .format(class_inst=cpp_class + '*')

        # Since this class supports serialization, we also add the pickle method.
        pickle_method = self.method_indent + \
            ".def(py::pickle({indent}    [](const {cpp_class} &a){{ /* __getstate__: Returns a string that encodes the state of the object */ return py::make_tuple(gtsam::serialize(a)); }},{indent}    [](py::tuple t){{ /* __setstate__ */ {cpp_class} obj; gtsam::deserialize(t[0].cast<std::string>(), obj); return obj; }}))"

        return serialize_method + deserialize_method + \
            pickle_method.format(cpp_class=cpp_class, indent=self.method_indent)

    def _wrap_print(self, ret: str, method: parser.Method, cpp_class: str,
                    args_names: List[str], args_signature_with_names: str,
                    py_args_names: str, prefix: str, suffix: str):
        """
        Update the print method to print to the output stream and append a __repr__ method.

        Args:
            ret (str): The result of the parser.
            method (parser.Method): The method to be wrapped.
            cpp_class (str): The C++ name of the class to which the method belongs.
            args_names (List[str]): List of argument variable names passed to the method.
            args_signature_with_names (str): C++ arguments containing their names and type signatures.
            py_args_names (str): The pybind11 formatted version of the argument list.
            prefix (str): Prefix to add to the wrapped method when writing to the cpp file.
            suffix (str): Suffix to add to the wrapped method when writing to the cpp file.

        Returns:
            str: The wrapped print method.
        """
        # Redirect stdout - see pybind docs for why this is a good idea:
        # https://pybind11.readthedocs.io/en/stable/advanced/pycpp/utilities.html#capturing-standard-output-from-ostream
        ret = ret.replace('self->print',
                          'py::scoped_ostream_redirect output; self->print')

        # Make __repr__() call .print() internally
        ret += '''{prefix}.def("__repr__",
                    [](const {cpp_class}& self{opt_comma}{args_signature_with_names}){{
                        gtsam::RedirectCout redirect;
                        self.{method_name}({method_args});
                        return redirect.str();
                    }}{py_args_names}){suffix}'''.format(
            prefix=prefix,
            cpp_class=cpp_class,
            opt_comma=', ' if args_names else '',
            args_signature_with_names=args_signature_with_names,
            method_name=method.name,
            method_args=", ".join(args_names) if args_names else '',
            py_args_names=py_args_names,
            suffix=suffix)
        return ret

    def _wrap_dunder(self,
                     method,
                     cpp_class,
                     container,
                     prefix,
                     suffix,
                     method_suffix=""):
        """
        Wrap a Python double-underscore (dunder) method.

        E.g. __len__() gets wrapped as `.def("__len__", [](gtsam::KeySet* self) {return self->size();})`

        Supported methods are:
        - __contains__(T x)
        - __len__()
        - __iter__()
        - __getitem__(size_t i), for a sequence
        - __getitem__(T key), for a map

        If the class has `__getitem__`, `container` is "sequence" or "map".
        """
        py_method = method.name + method_suffix
        args_names = method.args.names()
        py_args_names = self._py_args_names(method.args)
        args_signature_with_names = self._method_args_signature(method.args)
        self_signature = f"{cpp_class}* self"
        returns = ' -> decltype(auto)' if method.name == 'getitem' else ''

        if method.name == 'len':
            function_call = "return gtwrap::internal::container_size(*self, 0);"
        elif method.name == 'contains':
            function_call = f"return gtwrap::internal::container_contains(*self, {args_names[0]}, 0);"
        elif method.name == 'iter' and container == 'sequence':
            self_signature = "py::handle self"
            function_call = f"return gtwrap::internal::container_iterator<{cpp_class}>(self);"
        elif method.name == 'iter':
            make_iterator = 'make_key_iterator' if container == 'map' else 'make_iterator'
            function_call = f"return py::{make_iterator}(self->begin(), self->end());"
            # The iterator points into the container. Without this, the container
            # in `for key in graph.keys()` is gone when the loop starts.
            py_args_names += ', py::keep_alive<0, 1>()'
        elif method.name == 'getitem' and container == 'sequence':
            args_signature_with_names = f"py::ssize_t {args_names[0]}"
            function_call = f"return gtwrap::internal::container_element(self->at(gtwrap::internal::container_index({args_names[0]}, self->size())));"
        elif method.name == 'getitem':
            function_call = (
                f"try {{return gtwrap::internal::container_element(self->at({args_names[0]}));}} "
                "catch (const std::out_of_range& e) {throw py::key_error(e.what());}"
            )
        else:
            raise ValueError(
                f"Cannot wrap __{py_method}__ of class {cpp_class}.")

        ret = ('{prefix}.def("__{py_method}__",'
               '[]({self}{opt_comma}{args_signature_with_names}){returns}{{'
               '{function_call}'
               '}}'
               '{py_args_names}){suffix}'.format(
                   prefix=prefix,
                   py_method=py_method,
                   self=self_signature,
                   opt_comma=', ' if args_names else '',
                   args_signature_with_names=args_signature_with_names,
                   returns=returns,
                   function_call=function_call,
                   py_args_names=py_args_names,
                   suffix=suffix,
               ))

        return ret

    def _wrap_method(self,
                     method,
                     cpp_class,
                     prefix,
                     suffix,
                     method_suffix=""):
        """
        Wrap the `method` for the class specified by `cpp_class`.

        Args:
            method: The method to wrap.
            cpp_class: The C++ name of the class to which the method belongs.
            prefix: Prefix to add to the wrapped method when writing to the cpp file.
            suffix: Suffix to add to the wrapped method when writing to the cpp file.
            method_suffix: A string to append to the wrapped method name.
        """
        py_method = method.name + method_suffix
        cpp_method = method.to_cpp()

        args_names = method.args.names()
        py_args_names = self._py_args_names(method.args)
        args_signature_with_names = self._method_args_signature(method.args)

        # Special handling for the serialize/serializable method
        if cpp_method in ["serialize", "serializable"]:
            if self.use_boost_serialization:
                return self._wrap_serialization(cpp_class)
            else:
                return ""

        # Special handling of ipython specific methods
        # https://ipython.readthedocs.io/en/stable/config/integrating.html
        if cpp_method in self._ipython_special_methods:
            idx = self._ipython_special_methods.index(cpp_method)
            py_method = f"_repr_{self._ipython_special_methods[idx]}_"

        # Add underscore to disambiguate if the method name matches a python keyword
        py_method = self._python_name(py_method)

        is_method = isinstance(
            method, (parser.Method, instantiator.InstantiatedMethod))
        is_static = self._is_static_method(method)
        return_void = method.return_type.is_void()
        return_type = getattr(method.return_type, 'type1', None)
        return_ref = getattr(return_type, 'is_ref', False)
        return_const = getattr(return_type, 'is_const', False)

        # For methods returning const T&, use reference_internal policy
        # to avoid unnecessary copies and keep the returned reference alive.
        # A pair with a reference in it is itself returned by value.
        if return_ref and return_const and is_method:
            lambda_ret = '' if method.return_type.type2 else ' -> const auto&'
            ref_policy = ', py::return_value_policy::reference_internal'
        else:
            lambda_ret = self._adapter_return(method)
            ref_policy = ''

        docstring = self._callable_docstring(cpp_class, cpp_method, method)

        requires_lambda = (method.force_pybind_lambda
                           or self._is_specialized_callable(method)
                           or bool(method_suffix) or method.name == 'print')

        if requires_lambda:
            caller = cpp_class + "::" if not is_method else "self->"
            function_call = ('{opt_return} {caller}{method_name}'
                             '({args_names});'.format(
                                 opt_return='return'
                                 if not return_void else '',
                                 caller=caller,
                                 method_name=cpp_method,
                                 args_names=', '.join(args_names),
                             ))
            callable_binding = (
                '[]({opt_self}{opt_comma}{args_signature_with_names})'
                '{lambda_ret}{{{function_call}}}'.format(
                    opt_self=f'{cpp_class}* self' if is_method else '',
                    opt_comma=', '
                    if is_method and args_signature_with_names else '',
                    args_signature_with_names=args_signature_with_names,
                    lambda_ret=lambda_ret,
                    function_call=function_call,
                ))
        else:
            cpp_target = f'&{cpp_class}::{cpp_method}'
            callable_binding = self._full_signature_cast(
                cpp_target,
                method.return_type,
                method.args,
                cpp_class=None if is_static else cpp_class,
                is_const=is_method
                and bool(getattr(method, 'is_const', False)),
            )

        result = ('{prefix}.{cdef}("{py_method}",{callable_binding}{call_guard}'
                  '{ref_policy}{py_args_names}{docstring}){suffix}'.format(
                      prefix=prefix,
                      cdef="def_static" if is_static else "def",
                      py_method=py_method,
                      callable_binding=callable_binding,
                      call_guard=self._call_guard(method),
                      ref_policy=ref_policy,
                      py_args_names=py_args_names,
                      docstring=docstring,
                      suffix=suffix,
                  ))

        # Create __repr__ override
        # We allow all arguments to .print() and let the compiler handle type mismatches.
        if method.name == 'print':
            result = self._wrap_print(result, method, cpp_class, args_names,
                                      args_signature_with_names, py_args_names,
                                      prefix, suffix)

        return result

    def wrap_dunder_methods(self,
                            methods,
                            cpp_class,
                            prefix='\n' + ' ' * 8,
                            suffix=''):
        container = ""
        for method in methods:
            if method.name == 'getitem':
                # An index is a `size_t`. Keys have their own type.
                container = ('sequence' if method.args.to_cpp() == ['size_t']
                             else 'map')

        res = ""
        for method in methods:
            res += self._wrap_dunder(method=method,
                                     cpp_class=cpp_class,
                                     container=container,
                                     prefix=prefix,
                                     suffix=suffix)

        return res

    def wrap_methods(self,
                     methods,
                     cpp_class,
                     prefix='\n' + ' ' * 8,
                     suffix=''):
        """
        Wrap all the methods in the `cpp_class`.
        """
        res = ""
        for method in methods:

            # To avoid type confusion for insert
            if method.name == 'insert' and cpp_class == 'gtsam::Values':
                name_list = method.args.names()
                type_list = method.args.to_cpp()
                # inserting non-wrapped value types
                if type_list[0].strip() == 'size_t':
                    method_suffix = '_' + name_list[1].strip()
                    res += self._wrap_method(method=method,
                                             cpp_class=cpp_class,
                                             prefix=prefix,
                                             suffix=suffix,
                                             method_suffix=method_suffix)

            res += self._wrap_method(
                method=method,
                cpp_class=cpp_class,
                prefix=prefix,
                suffix=suffix,
            )

        return res

    def wrap_variable(self,
                      namespace,
                      module_var,
                      variable,
                      prefix='\n' + ' ' * 8):
        """
        Wrap a variable that's not part of a class (i.e. global)
        """
        variable_value = ""
        if variable.default is None:
            variable_value = variable.name
        else:
            variable_value = variable.default

        return ('{prefix}gtwrap::internal::bind_variable('
                '{module_var}, "{variable_name}", '
                '{namespace}{variable_value});').format(
            prefix=prefix,
            module_var=module_var,
            variable_name=variable.name,
            namespace=namespace,
            variable_value=variable_value)

    def wrap_properties(self, properties, cpp_class, prefix='\n' + ' ' * 8):
        """Wrap all the properties in the `cpp_class`."""
        res = ""
        for prop in properties:
            docstring = self._docstring(
                self.xml_parser.extract_variable_docstring, cpp_class,
                prop.name)
            res += ('{prefix}.def_{property}("{python_name}", '
                    '&{cpp_class}::{property_name}{docstring})'.format(
                        prefix=prefix,
                        property="readonly"
                        if prop.ctype.is_const else "readwrite",
                        cpp_class=cpp_class,
                        python_name=self._python_name(prop.name),
                        property_name=prop.name,
                        docstring=docstring,
                    ))
        return res

    def wrap_operators(self, operators, cpp_class, prefix='\n' + ' ' * 8):
        """Wrap all the overloaded operators in the `cpp_class`."""
        res = ""
        template = "{prefix}.def({{0}})".format(prefix=prefix)
        for op in operators:
            if op.operator == "[]":  # __getitem__
                res += "{prefix}.def(\"__getitem__\", &{cpp_class}::operator[])".format(
                    prefix=prefix, cpp_class=cpp_class)
            elif op.operator == "()":  # __call__
                res += "{prefix}.def(\"__call__\", &{cpp_class}::operator())".format(
                    prefix=prefix, cpp_class=cpp_class)
            elif op.is_unary:
                res += template.format("{0}py::self".format(op.operator))
            else:
                res += template.format("py::self {0} py::self".format(
                    op.operator))
        return res

    def wrap_enum(self, enum, class_name='', module=None, prefix=' ' * 4):
        """
        Wrap an enum.

        Args:
            enum: The parsed enum to wrap.
            class_name: The class under which the enum is defined.
            prefix: The amount of indentation.
        """
        if module is None:
            module = self._gen_module_var(enum.namespaces())

        cpp_class = enum.cpp_typename().to_cpp()
        if class_name:
            # If class_name is provided, add that as the namespace
            cpp_class = class_name + "::" + cpp_class

        extract = self.xml_parser.extract_enum_docstring
        res = '{prefix}py::enum_<{cpp_class}>({module}, "{enum.name}", py::arithmetic(){docstring})'.format(
            prefix=prefix,
            module=module,
            enum=enum,
            cpp_class=cpp_class,
            docstring=self._docstring(extract, cpp_class))
        for enumerator in enum.enumerators:
            res += '\n{prefix}    .value("{python_name}", {cpp_class}::{enumerator.name}{docstring})'.format(
                prefix=prefix,
                python_name=self._python_name(enumerator.name),
                enumerator=enumerator,
                cpp_class=cpp_class,
                docstring=self._docstring(extract, cpp_class,
                                          enumerator.name))
        res += ";\n\n"
        return res

    def wrap_enums(self,
                   enums,
                   instantiated_class,
                   module_var,
                   prefix=' ' * 4):
        """Wrap multiple enums defined in a class."""
        cpp_class = instantiated_class.to_cpp()
        res = ''

        for enum in enums:
            res += "\n" + self.wrap_enum(
                enum, class_name=cpp_class, module=module_var, prefix=prefix)
        return res

    def _class_binding_type(self, instantiated_class):
        """Return the complete ``py::class_`` type for a wrapped class."""
        cpp_class = instantiated_class.to_cpp()
        if instantiated_class.parent_class:
            class_parent = f"{instantiated_class.parent_class}, "
        else:
            class_parent = ''

        return ('py::class_<{cpp_class}, {class_parent}'
                'std::shared_ptr<{cpp_class}>>').format(
                    cpp_class=cpp_class, class_parent=class_parent)

    @staticmethod
    def _cpp_identifier(value):
        """Convert a generated name into a valid, deterministic C++ identifier."""
        identifier = re.sub(r'[^0-9A-Za-z_]', '_', value)
        if identifier and identifier[0].isdigit():
            identifier = '_' + identifier
        return identifier

    def _class_var(self, instantiated_class):
        """Return a class-handle variable unique within a generated file."""
        module_var = self._gen_module_var(instantiated_class.namespaces())
        return self._cpp_identifier(
            f"gtwrap_class_{module_var}_{instantiated_class.name}")

    def declare_instantiated_class(
            self, instantiated_class: instantiator.InstantiatedClass):
        """Register a class without binding any of its callables."""
        module_var = self._gen_module_var(instantiated_class.namespaces())
        cpp_class = instantiated_class.to_cpp()
        if cpp_class in self.ignore_classes:
            return ""
        class_type = self._class_binding_type(instantiated_class)
        class_var = self._class_var(instantiated_class)
        docstring = self._docstring(self.xml_parser.extract_class_docstring,
                                    cpp_class)

        # Nested enums need the owning Python class object as their scope.
        if instantiated_class.enums:
            declaration = (
                '\n    {class_type} {class_var}({module_var}, "{class_name}"'
                '{docstring});'
            ).format(class_type=class_type,
                     class_var=class_var,
                     module_var=module_var,
                     class_name=instantiated_class.name,
                     docstring=docstring)
            declaration += self.wrap_enums(instantiated_class.enums,
                                           instantiated_class, class_var)
            return declaration

        return ('\n    {class_type}({module_var}, "{class_name}"{docstring});\n'
                ).format(class_type=class_type,
                         module_var=module_var,
                         class_name=instantiated_class.name,
                         docstring=docstring)

    def bind_instantiated_class(
            self, instantiated_class: instantiator.InstantiatedClass):
        """Bind a class after all generated types have been registered."""
        module_var = self._gen_module_var(instantiated_class.namespaces())
        cpp_class = instantiated_class.to_cpp()
        if cpp_class in self.ignore_classes:
            return ""

        wrapped_members = (
            self.wrap_ctors(instantiated_class) +
            self.wrap_methods(instantiated_class.methods, cpp_class) +
            self.wrap_methods(instantiated_class.static_methods, cpp_class) +
            self.wrap_dunder_methods(instantiated_class.dunder_methods,
                                     cpp_class) +
            self.wrap_properties(instantiated_class.properties, cpp_class) +
            self.wrap_operators(instantiated_class.operators, cpp_class))

        if not wrapped_members:
            return ""

        class_type = self._class_binding_type(instantiated_class)
        class_var = self._class_var(instantiated_class)
        return (
            '\n    auto {class_var} = py::reinterpret_borrow<{class_type}>('
            '{module_var}.attr("{class_name}"));'
            '\n    {class_var}{wrapped_members};\n').format(
                class_var=class_var,
                class_type=class_type,
                module_var=module_var,
                class_name=instantiated_class.name,
                wrapped_members=wrapped_members)

    def disable_inherited_pickle(
            self, instantiated_class: instantiator.InstantiatedClass):
        """Don't let a class without `serialize()` use the one of its base."""
        if (not self.use_boost_serialization
                or not instantiated_class.parent_class
                or instantiated_class.to_cpp() in self.ignore_classes
                or any(method.name in ("serialize", "serializable")
                       for method in instantiated_class.methods)):
            return ""

        module_var = self._gen_module_var(instantiated_class.namespaces())
        return ('\n    gtwrap::internal::disable_inherited_pickle('
                f'{module_var}, "{instantiated_class.name}");\n')

    def declare_instantiated_declaration(
            self, instantiated_decl: instantiator.InstantiatedDeclaration):
        """Register an instantiated forward declaration."""
        module_var = self._gen_module_var(instantiated_decl.namespaces())
        cpp_class = instantiated_decl.to_cpp()
        if cpp_class in self.ignore_classes:
            return ""

        res = ('\n    py::class_<{cpp_class}, '
               'std::shared_ptr<{cpp_class}>>({module_var}, "{class_name}");'
               ).format(cpp_class=cpp_class,
                        class_name=instantiated_decl.name,
                        module_var=module_var)
        return res

    def declare_stl_class(self, stl_class):
        """Register an STL container class without binding its members."""
        module_var = self._gen_module_var(stl_class.namespaces())
        cpp_class = stl_class.to_cpp()
        if cpp_class in self.ignore_classes:
            return ""

        return ('\n    {class_type}({module_var}, "{class_name}");\n').format(
            class_type=self._class_binding_type(stl_class),
            module_var=module_var,
            class_name=stl_class.name)

    def bind_stl_class(self, stl_class):
        """Bind an STL container after all generated types are registered."""
        module_var = self._gen_module_var(stl_class.namespaces())
        cpp_class = stl_class.to_cpp()
        if cpp_class in self.ignore_classes:
            return ""

        wrapped_members = (
            self.wrap_ctors(stl_class) +
            self.wrap_methods(stl_class.methods, cpp_class) +
            self.wrap_methods(stl_class.static_methods, cpp_class) +
            self.wrap_properties(stl_class.properties, cpp_class))
        if not wrapped_members:
            return ""

        class_type = self._class_binding_type(stl_class)
        class_var = self._class_var(stl_class)
        return (
            '\n    auto {class_var} = py::reinterpret_borrow<{class_type}>('
            '{module_var}.attr("{class_name}"));'
            '\n    {class_var}{wrapped_members};\n').format(
                class_var=class_var,
                class_type=class_type,
                module_var=module_var,
                class_name=stl_class.name,
                wrapped_members=wrapped_members)

    def wrap_functions(self,
                       functions,
                       namespace,
                       prefix='\n' + ' ' * 8,
                       suffix=''):
        """
        Wrap all the global functions.
        """
        res = ""
        for function in functions:

            function_name = function.name

            # Add underscore to disambiguate if the function name matches a python keyword
            python_keywords = self.python_keywords + ['print']
            if function_name in python_keywords:
                function_name = function_name + "_"

            cpp_method = function.to_cpp()

            is_static = isinstance(function, parser.StaticMethod)
            return_void = function.return_type.is_void()
            args_names = function.args.names()
            py_args_names = (
                self._py_args_names(function.args) +
                self._callable_docstring(namespace, cpp_method, function))
            args_signature = self._method_args_signature(function.args)

            caller = namespace + "::"
            if (function.force_pybind_lambda
                    or self._is_specialized_callable(function)):
                function_call = ('{opt_return} {caller}{function_name}'
                                 '({args_names});'.format(
                                     opt_return='return'
                                     if not return_void else '',
                                     caller=caller,
                                     function_name=cpp_method,
                                     args_names=', '.join(args_names),
                                 ))
                callable_binding = (
                    '[]({args_signature}){lambda_ret}{{'
                    '{function_call}'
                    '}}'.format(
                        args_signature=args_signature,
                        lambda_ret=self._adapter_return(function),
                        function_call=function_call,
                    ))
            else:
                cpp_target = f'&{caller}{cpp_method}'
                callable_binding = self._full_signature_cast(
                    cpp_target, function.return_type, function.args)

            ret = ('{prefix}.{cdef}("{function_name}",{callable_binding}'
                   '{call_guard}{py_args_names}){suffix}'.format(
                       prefix=prefix,
                       cdef="def_static" if is_static else "def",
                       function_name=function_name,
                       callable_binding=callable_binding,
                       call_guard=self._call_guard(function),
                       py_args_names=py_args_names,
                       suffix=suffix))

            res += ret

        return res

    def _partial_match(self, namespaces1, namespaces2):
        for i in range(min(len(namespaces1), len(namespaces2))):
            if namespaces1[i] != namespaces2[i]:
                return False
        return True

    def _gen_module_var(self, namespaces):
        """Get the Pybind11 module name from the namespaces."""
        # We skip the first value in namespaces since it is empty
        sub_module_namespaces = namespaces[len(self.top_module_namespaces):]
        return "m_{}".format('_'.join(sub_module_namespaces))

    def _add_namespaces(self, name, namespaces):
        if namespaces:
            # Ignore the first empty global namespace.
            idx = 1 if not namespaces[0] else 0
            return '::'.join(namespaces[idx:] + [name])
        else:
            return name

    def wrap_namespace(self, namespace):
        """Generate declaration and binding phases for ``namespace``."""
        declarations = ""
        bindings = ""
        includes = ""

        namespaces = namespace.full_namespaces()
        if not self._partial_match(namespaces, self.top_module_namespaces):
            return "", "", ""

        if len(namespaces) < len(self.top_module_namespaces):
            for element in namespace.content:
                if isinstance(element, parser.Include):
                    include = "{}\n".format(element)
                    # replace the angle brackets with quotes
                    include = include.replace('<', '"').replace('>', '"')
                    includes += include
                if isinstance(element, parser.Namespace):
                    (
                        namespace_declarations,
                        namespace_bindings,
                        includes_namespace,
                    ) = self.wrap_namespace(  # noqa
                        element)
                    declarations += namespace_declarations
                    bindings += namespace_bindings
                    includes += includes_namespace
        else:
            module_var = self._gen_module_var(namespaces)

            if len(namespaces) > len(self.top_module_namespaces):
                declarations += (
                    '\n' + ' ' * 4 + 'pybind11::module {module_var} = '
                    '{parent_module_var}.def_submodule("{namespace}", "'
                    '{namespace} submodule");\n'.format(
                        module_var=module_var,
                        namespace=namespace.name,
                        parent_module_var=self._gen_module_var(
                            namespaces[:-1]),
                    ))
                bindings += (
                    '\n' + ' ' * 4 + 'pybind11::module {module_var} = '
                    'py::reinterpret_borrow<pybind11::module>('
                    '{parent_module_var}.attr("{namespace}"));\n'.format(
                        module_var=module_var,
                        namespace=namespace.name,
                        parent_module_var=self._gen_module_var(
                            namespaces[:-1]),
                    ))

            # Wrap an include statement, namespace, class or enum
            for element in namespace.content:
                if isinstance(element, parser.Include):
                    include = "{}\n".format(element)
                    # replace the angle brackets with quotes
                    include = include.replace('<', '"').replace('>', '"')
                    includes += include
                elif isinstance(element, parser.Namespace):
                    (namespace_declarations, namespace_bindings,
                     includes_namespace) = self.wrap_namespace(element)
                    declarations += namespace_declarations
                    bindings += namespace_bindings
                    includes += includes_namespace

                elif isinstance(element, instantiator.InstantiatedClass):
                    declarations += self.declare_instantiated_class(element)
                    bindings += self.bind_instantiated_class(element)
                    bindings += self.disable_inherited_pickle(element)

                elif isinstance(element, instantiator.InstantiatedDeclaration):
                    declarations += self.declare_instantiated_declaration(
                        element)

                elif isinstance(element, parser.Variable):
                    variable_namespace = self._add_namespaces('', namespaces)
                    bindings += self.wrap_variable(
                        namespace=variable_namespace,
                        module_var=module_var,
                        variable=element,
                        prefix='\n' + ' ' * 4)

                elif isinstance(element, parser.Enum):
                    declarations += self.wrap_enum(element)

            # Global functions.
            all_funcs = [
                func for func in namespace.content
                if isinstance(func, (parser.GlobalFunction,
                                     instantiator.InstantiatedGlobalFunction))
            ]
            bindings += self.wrap_functions(
                all_funcs,
                self._add_namespaces('', namespaces)[:-2],
                prefix='\n' + ' ' * 4 + module_var,
                suffix=';',
            )

        return declarations, bindings, includes

    def _boost_exports(self, stem):
        """Optionally share a namespace's keys and implementations with other modules."""
        namespace = self.boost_export_namespace
        local, keys, implementations = [], [], []
        names = {}
        for cpp_class in self._serializing_classes:
            # Keep the historical archive name for types containing macro commas.
            name = cpp_class
            alias = ""
            if ',' in cpp_class:
                name = re.sub("[,:<> ]", "", cpp_class)
                alias = f"typedef {cpp_class} {name};\n"
            if namespace and name in names and names[name] != cpp_class:
                raise ValueError(f"Conflicting Boost export name {name} for "
                                 f"{names[name]} and {cpp_class}")
            names[name] = cpp_class
            if namespace and cpp_class.startswith(namespace + "::"):
                keys.append(f"{alias}BOOST_CLASS_EXPORT_KEY({name})\n")
                implementations.append(f"BOOST_CLASS_EXPORT_IMPLEMENT({name})\n")
            else:
                local.append(f"{alias}BOOST_CLASS_EXPORT({name})\n")

        if namespace:
            if not keys:
                raise ValueError(f"No serializable classes in {stem} for {namespace}")
            key_header = f"{stem}_boost_keys.h"
            impl_header = f"{stem}_boost_implement.h"
            preamble = "// Generated by gtwrap. Do not edit.\n#pragma once\n"
            self.boost_headers = {
                key_header: preamble + "#include <boost/serialization/export.hpp>\n"
                + "".join(keys),
                impl_header: preamble + f'#include "{key_header}"\n'
                + "".join(implementations),
            }
            local.insert(0, f'#include "{impl_header}"\n')
        return "".join(local)

    def wrap_file(self,
                  content,
                  module_name=None,
                  submodules=None,
                  source_name="<string>"):
        """
        Wrap the code in the interface file.

        Args:
            content: The contents of the interface file.
            module_name: The name of the module.
            submodules: List of other interface file names that should be linked to.
            source_name: Name of the interface file for parser diagnostics.
        """
        required_template_fields = (
            'module_def',
            'submodules',
            'declaration_module_def',
            'binding_module_def',
            'wrapped_declarations',
            'wrapped_bindings',
            'module_init',
        )
        missing_template_fields = [
            field for field in required_template_fields
            if '{' + field + '}' not in self.module_template
        ]
        if missing_template_fields:
            raise ValueError(
                'Pybind module template is missing declare-then-bind fields: '
                + ', '.join(missing_template_fields))

        # Parse the contents of the interface file
        module = parser.Module.parse_string(content, source_name=source_name)
        # Instantiate all templates
        module = instantiator.instantiate_namespace(module)

        wrapped_declarations, wrapped_bindings, includes = self.wrap_namespace(
            module)

        if self.use_boost_serialization:
            includes += "#include <boost/serialization/export.hpp>"

            boost_class_export = self._boost_exports(Path(source_name).stem)
        else:
            boost_class_export = ""

        # Reset the serializing classes list
        self._serializing_classes = []

        phase_name = self._cpp_identifier(module_name)
        declaration_function = f"gtwrap_declare_{phase_name}"
        binding_function = f"gtwrap_bind_{phase_name}"
        declaration_module_def = (
            f"void {declaration_function}(py::module_ &m_)")
        binding_module_def = f"void {binding_function}(py::module_ &m_)"

        if submodules is not None:
            module_def = "PYBIND11_MODULE({0}, m_)".format(module_name)
            submodule_declarations = []
            declare_calls = [f"{declaration_function}(m_);"]
            bind_calls = [f"{binding_function}(m_);"]

            for submodule in submodules:
                submodule_name = self._cpp_identifier(submodule)
                declare_function = f"gtwrap_declare_{submodule_name}"
                bind_function = f"gtwrap_bind_{submodule_name}"
                submodule_declarations.extend([
                    f"void {declare_function}(py::module_ &);",
                    f"void {bind_function}(py::module_ &);",
                ])
                declare_calls.append(f"{declare_function}(m_);")
                bind_calls.append(f"{bind_function}(m_);")

            submodules = submodule_declarations
            module_initialization = "\n".join(declare_calls + bind_calls)

        else:
            module_def = "void {0}(py::module_ &m_)".format(module_name)
            submodules = []
            module_initialization = "\n".join([
                f"{declaration_function}(m_);",
                f"{binding_function}(m_);",
            ])

        includes += self.ARG_POLICY_SUPPORT
        if 'gtwrap::internal::container_' in wrapped_bindings:
            includes += self.CONTAINER_SUPPORT
        if 'gtwrap::internal::bind_variable(' in wrapped_bindings:
            includes += self.VARIABLE_BINDING_SUPPORT
        if 'gtwrap::internal::disable_inherited_pickle(' in wrapped_bindings:
            includes += self.INHERITED_PICKLE_SUPPORT

        return self.module_template.format(
            module_def=module_def,
            declaration_module_def=declaration_module_def,
            binding_module_def=binding_module_def,
            module_name=module_name,
            includes=includes,
            wrapped_declarations=wrapped_declarations,
            wrapped_bindings=wrapped_bindings,
            module_init=module_initialization,
            # Alias retained for templates transitioning from the old
            # single-phase placeholder.
            wrapped_namespace=module_initialization,
            boost_class_export=boost_class_export,
            submodules="\n".join(submodules),
            submodules_init="",
        )

    def wrap_submodule(self, source):
        """
        Wrap a list of submodule files, i.e. a set of interface files which are
        in support of a larger wrapping project.

        E.g. This is used in GTSAM where we have a main gtsam.i, but various smaller .i files
        which are the submodules.
        The benefit of this scheme is that it reduces compute and memory usage during compilation.

        Args:
            source: Interface file which forms the submodule.
        """
        filename = Path(source).name
        module_name = Path(source).stem

        # Read in the complete interface (.i) file
        with open(source, "r", encoding="UTF-8") as f:
            content = f.read()
        # Wrap the read-in content
        cc_content = self.wrap_file(content,
                                    module_name=module_name,
                                    source_name=source)

        # Generate the C++ code which Pybind11 will use.
        with open(filename.replace(".i", ".cpp"), "w", encoding="UTF-8") as f:
            f.write(cc_content)

    def wrap(self, sources, main_module_name):
        """
        Wrap all the main interface file.

        Args:
            sources: List of all interface files.
                The first file should be the main module.
            main_module_name: The name for the main module.
        """
        main_module = sources[0]

        # Get all the submodule names.
        submodules = []
        for source in sources[1:]:
            module_name = Path(source).stem
            submodules.append(module_name)

        with open(main_module, "r", encoding="UTF-8") as f:
            content = f.read()
        cc_content = self.wrap_file(content,
                                    module_name=self.module_name,
                                    submodules=submodules,
                                    source_name=main_module)

        # Generate the C++ code which Pybind11 will use.
        with open(main_module_name, "w", encoding="UTF-8") as f:
            f.write(cc_content)
