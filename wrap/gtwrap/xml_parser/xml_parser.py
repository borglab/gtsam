import re
import sys
from pathlib import Path
import xml.etree.ElementTree as ET


class XMLDocParser:
    """
    Parses and extracts docs from Doxygen-generated XML.
    """

    def __init__(self):
        # Verbosity is useful for investigating functions that cause problems for extract_docstring.
        # Set this to true to have useful information for debugging this class, as in the CLI
        # function at the bottom of this class.
        self._verbose = False
        # Cache parsed XML trees, because most classes have many methods
        self._parsed_xml_cache = {}
        # Cache the XML files of all classes and namespaces in a folder
        self._class_files_cache = {}

    def parse_xml(self, xml_file: Path | str):
        """
        Get the ElementTree of an XML file given the file name.
        Uses a cache to avoid re-parsing.
        If an error occurs, prints a warning and returns None.
        """
        file_key = str(xml_file)
        if file_key not in self._parsed_xml_cache:
            tree = None
            try:
                tree = ET.parse(xml_file)
            except FileNotFoundError:
                print(f"Warning: XML file '{xml_file}' not found.")
            except ET.ParseError:
                print(f"Warning: Failed to parse XML file '{xml_file}'.")
            self._parsed_xml_cache[file_key] = tree  # Also caches a failure
        return self._parsed_xml_cache[file_key]

    def _class_files(self, xml_folder: str) -> dict[str, str]:
        """Return the XML files of all classes, structs and namespaces."""
        if xml_folder not in self._class_files_cache:
            index = self.parse_xml(Path(xml_folder) / "index.xml")
            self._class_files_cache[xml_folder] = {
                compound.findtext("name", "").replace(" ", ""):
                str(Path(xml_folder) / f"{compound.get('refid')}.xml")
                for compound in ([] if index is None else index.getroot())
                if compound.get("kind") in ("class", "struct", "namespace")
            }
        return self._class_files_cache[xml_folder]

    def _parse_class(self, xml_file: str | None) -> ET.Element | None:
        """Return the <compounddef> of an XML file."""
        tree = self.parse_xml(xml_file) if xml_file else None
        return None if tree is None else tree.find("compounddef")

    @staticmethod
    def _split_template(name: str) -> tuple[str, list[str]]:
        """Split e.g. `Map<Key, Box<int>>` into `Map` and [`Key`, `Box<int>`]."""
        name = name.replace(" ", "")
        if not name.endswith(">"):
            return name, []
        name, _, rest = name[:-1].partition("<")
        args, depth = [""], 0
        for character in rest:
            depth += (character in "<(") - (character in ">)")
            if character == "," and depth == 0:
                args.append("")
            else:
                args[-1] += character
        return name, args

    def _find_class(self, xml_folder: str, name: str, namespace: str = ""):
        """
        Find a class, struct or namespace.

        Doxygen lists `Box<int>` as `Box`, and a typedef in its namespace.

        Args:
            xml_folder (str): The path to the folder that contains all of the Doxygen-generated XML.
            name (str): The C++ name.
            namespace (str): The namespace in which C++ uses this name. Then looks there first, and in the ones around it.

        Returns:
            tuple[ET.Element | None, list[str]]: its <compounddef>, and the template arguments
        """
        files = self._class_files(xml_folder)
        full_name = f"{namespace}::{name}" if namespace else name
        template, args = self._split_template(full_name)
        file = files.get(full_name.replace(" ", "")) or files.get(template)
        if file:
            compound = self._parse_class(file)
            if compound is not None and compound.find("sectiondef") is None:
                # Without members, it may just declare a specialization.
                special = [
                    files[special_name] for special_name in files
                    if special_name.startswith(template + "<")
                ]
                if len(special) == 1:
                    compound = self._parse_class(special[0])
            return compound, args

        scope, _, alias = template.rpartition("::")
        compound = self._parse_class(files.get(scope))
        if compound is not None:
            cpp_type = self._child_text(
                compound, "sectiondef/memberdef[@kind='typedef']"
                f"[name='{alias}']/type")
            if cpp_type not in ("", alias):
                return self._find_class(xml_folder, cpp_type, scope)

        if not namespace:
            return None, []
        return self._find_class(xml_folder, name,
                                namespace.rpartition("::")[0])

    def _with_bases(self, xml_folder: str, name: str) -> list[ET.Element]:
        """Return the <compounddef> of a class, and then those of its bases."""
        compounds = []
        remaining = [(name, "")]
        while remaining:
            name, namespace = remaining.pop(0)
            compound, args = self._find_class(xml_folder, name, namespace)
            if compound is None:
                self.print_if_verbose(f"Could not find the XML of '{name}'.")
            elif compound not in compounds:
                compounds.append(compound)
                full_name = compound.findtext("compoundname", "")
                namespace = self._split_template(full_name)[0].rpartition(
                    "::")[0]
                # A base can be a template parameter.
                args = dict(zip(self._template_params(compound), args))
                for base in map(self._text,
                                compound.findall("basecompoundref")):
                    remaining.append((args.get(base, base), namespace))
        return compounds

    @classmethod
    def _child_text(cls, element: ET.Element, tag: str) -> str:
        """Return the text of a child, or an empty string."""
        child = element.find(tag)
        return "" if child is None else cls._text(child)

    @classmethod
    def _template_params(cls, element: ET.Element) -> list[str]:
        """Return the names of the template parameters of a class or function."""
        return [
            param.findtext("declname")
            or cls._child_text(param, "type").split(" ")[-1]
            for param in element.findall("templateparamlist/param")
        ]

    @staticmethod
    def _param_name(param: ET.Element) -> str:
        """Return the name of a function parameter."""
        return param.findtext("declname") or param.findtext("defname", "")

    @staticmethod
    def _simplify_type(cpp_type: str) -> str:
        """Remove what C++ and the interface file can write in different ways."""
        cpp_type = re.sub(r"\b(typename|class|struct)\b", "", cpp_type).strip()
        # Spaces, except in `const Key&`
        cpp_type = re.sub(r"\s+(?=\W)|(?<=\W)\s+", "", cpp_type)
        # Scopes, such as `gtsam::` or `Box<int>::`
        return re.sub(r"(\w+(<[^<>]*>)?::)+(?=\w)", "", cpp_type)

    def _class_name(self, compound: ET.Element) -> str:
        """Return the name of a class without its scope and template."""
        name = self._split_template(compound.findtext("compoundname", ""))[0]
        return name.rpartition("::")[2]

    def _fit(self, function: ET.Element, compound: ET.Element, cpp_class: str,
             arg_names: list[str], arg_types: list[str], is_const: bool):
        """
        Check how well a documented function fits a wrapped one.

        Returns:
            tuple | None: larger for a better fit, and None if it can't be this function
        """
        params = function.findall("param")
        omitted = params[len(arg_names):]
        if len(arg_names) > len(params) or any(
                param.find("defval") is None for param in omitted):
            return None

        # In its own functions, a class can leave out its template arguments.
        class_name = self._class_name(compound)
        cpp_class = self._simplify_type(cpp_class)
        # These stand for any type.
        template_params = (self._template_params(compound) +
                           self._template_params(function))

        similar_types = same_types = same_names = fixed_words = 0
        for param, arg_name, arg_type in zip(params, arg_names, arg_types):
            same_names += arg_name == self._param_name(param)
            param_type = re.sub(
                rf"\b{class_name}<[^<>]*>", class_name,
                self._simplify_type(self._child_text(param, "type")))
            arg_type = re.sub(rf"\b{re.escape(cpp_class)}(?!\w)", class_name,
                              self._simplify_type(arg_type))
            same_types += param_type == arg_type

            # If C++ converts the argument, this can differ.
            param_type, arg_type = (re.sub(r"\bconst |[&*]", "", cpp_type)
                                    for cpp_type in (param_type, arg_type))
            pattern = re.sub(
                r"\w+", lambda word: ".+"
                if word[0] in template_params else word[0],
                re.escape(param_type))
            if re.fullmatch(pattern, arg_type):
                similar_types += 1
                # C++ prefers `vector<T>` to `T`.
                fixed_words += sum(word not in template_params
                                   for word in re.findall(r"\w+", param_type))

            # Doxygen doesn't list the copy constructor that C++ adds.
            if (function.findtext("name") == class_name == arg_type !=
                    param_type):
                return None

        return (similar_types, same_types, same_names, fixed_words,
                -len(omitted), is_const == (function.get("const") == "yes"),
                function.find("templateparamlist") is None)

    def extract_docstring(self,
                          xml_folder: str,
                          cpp_class: str,
                          cpp_method: str,
                          method_args_names: list[str],
                          method_args_types: list[str] | None = None,
                          is_const: bool = False):
        """
        Extract the docstrings for a C++ class's method from the Doxygen-generated XML.
        Also searches the base classes, and works for a function in a namespace.

        Args:
            xml_folder (str): The path to the folder that contains all of the Doxygen-generated XML.
            cpp_class (str): The name of the C++ class or namespace that contains the function whose docstring is to be extracted.
            cpp_method (str): The name of the C++ method whose docstring is to be extracted. Empty for a constructor.
            method_args_names (list): A list of the names of the cpp_method's parameters.
            method_args_types (list): Their types. They select the overload.
            is_const (bool): Whether the method is const.
        """
        self.print_if_verbose(
            f"--- Attempting to extract docs for {cpp_class}.{cpp_method} ---")

        name, template_args = self._split_template(cpp_method)
        args_types = method_args_types or [""] * len(method_args_names)
        compounds = self._with_bases(xml_folder, cpp_class)
        if not name and compounds:
            compounds = compounds[:1]
            name = self._class_name(compounds[0])
        fits = []
        for position, compound in enumerate(compounds):
            for function in compound.findall(
                    "sectiondef/memberdef[@kind='function']"
                    f"[name='{name}']"):
                # Template arguments can only select a template.
                if function.get("prot", "public") != "public" or (
                        template_args
                        and function.find("templateparamlist") is None):
                    continue
                fit = self._fit(function, compound, cpp_class,
                                method_args_names, args_types, is_const)
                self.print_if_verbose(
                    f"  {function.findtext('definition')}"
                    f"{function.findtext('argsstring')}: {fit}")
                if fit:
                    # The class comes before its bases.
                    fits.append(((*fit, -position), function))

        best = max((fit for fit, _ in fits), default=None)
        docstrings = {
            self._function_docstring(function, method_args_names)
            for fit, function in fits if fit == best
        }
        # Without a best fit, it isn't clear which function C++ calls.
        return docstrings.pop() if len(docstrings) == 1 else ""

    def _function_docstring(self, function: ET.Element,
                            args_names: list[str]) -> str:
        """Format the docs of a function, with the parameter names of Python."""
        params = [
            self._param_name(param) for param in function.findall("param")
        ]
        return self.get_formatted_docstring(function,
                                            params[len(args_names):],
                                            dict(zip(params, args_names)))

    def extract_class_docstring(self, xml_folder: str, cpp_class: str) -> str:
        """Extract the docstring of a class."""
        compound, _ = self._find_class(xml_folder, cpp_class)
        return ("" if compound is None else self.get_formatted_docstring(
            compound, []))

    def extract_variable_docstring(self, xml_folder: str, cpp_class: str,
                                   name: str) -> str:
        """Extract the docstring of a member variable of a class or its bases."""
        for compound in self._with_bases(xml_folder, cpp_class):
            variable = compound.find(
                f"sectiondef/memberdef[@kind='variable'][name='{name}']")
            if variable is not None:
                return self.get_formatted_docstring(variable, [])
        return ""

    def extract_enum_docstring(self,
                               xml_folder: str,
                               cpp_enum: str,
                               enumerator: str = "") -> str:
        """Extract the docstring of an enum or one of its values."""
        scope, _, name = cpp_enum.rpartition("::")
        path = f"sectiondef/memberdef[@kind='enum'][name='{name}']"
        if enumerator:
            path += f"/enumvalue[name='{enumerator}']"
        compound, _ = self._find_class(xml_folder, scope)
        element = None if compound is None else compound.find(path)
        return ("" if element is None else self.get_formatted_docstring(
            element, []))

    @classmethod
    def _text(cls, element: ET.Element) -> str:
        """
        Get the text of an element and its children, with all spaces.
        Parameters and return values are left out, they have their own sections.
        """
        if element.tag == 'sp':  # A space in a code block
            return ' '
        kind = element.get('kind', '')
        if element.tag == 'parameterlist' or (element.tag == 'simplesect'
                                              and kind == 'return'):
            return ''
        if element.tag in ('itemizedlist', 'orderedlist'):
            return ''.join(f'\n- {cls._text(item).strip()}'
                           for item in element) + '\n'
        text = (element.text or '') + ''.join(
            cls._text(child) + (child.tail or '') for child in element)
        if element.tag == 'simplesect' and kind != 'par':  # Such as a note
            return f'{kind.capitalize()}: {text.strip()}'
        return text

    def get_formatted_docstring(self,
                                member_def: 'ET.Element',
                                ignored_params: list,
                                python_names: dict[str, str] | None = None):
        """Gets the formatted docstring for the supplied XML element representing a member definition.

        Args:
            member_def (xml.etree.ElementTree.Element): The member definition to document.
            ignored_params (list): The optional parameters which should be ignored *for this specific overload match*, if any.
            python_names (dict): The names of the parameters in Python, if they have other names in C++.

        Returns:
            str: The formatted docstring. Returns empty string if member_def lacks documentation tags.
        """
        docstring = ""
        has_content = False

        # Location info for debugging which definition is being used
        location_elem = member_def.find('location')
        loc_info = f"(from {location_elem.attrib.get('file', '?')}:{location_elem.attrib.get('line', '?')})" if location_elem is not None else ""
        self.print_if_verbose(f"  Formatting docstring {loc_info}")

        brief_description = member_def.find("./briefdescription")
        detailed_description = member_def.find("./detaileddescription")

        # Add the brief description first, if it exists and has content.
        if brief_description is not None:
            brief_text = "".join(
                self._text(para)
                for para in brief_description.findall("para")).strip()
            if brief_text:
                docstring += brief_text
                has_content = True
                self.print_if_verbose(f"    Brief: {brief_text}")

        # Add the detailed description. This includes the parameter list and the return value.
        if detailed_description is not None:
            detailed_content = ""
            # Add detailed description paragraphs. Without an empty line in
            # between, the last one also contains the parameters.
            has_detailed_para = False
            for element in list(detailed_description):
                if element.tag == "para" or element.tag.startswith("sect"):
                    para_text = self._text(element).strip()
                    if para_text:
                        detailed_content += para_text + "\n\n"
                        has_detailed_para = True

            if has_detailed_para:
                if has_content:  # Add newline if brief description was present
                    docstring += "\n\n"  # Use two newlines for separation like Sphinx
                detailed_content = detailed_content.strip()
                docstring += detailed_content
                has_content = True
                self.print_if_verbose(
                    f"    Detailed Paras: {detailed_content}")

            # Add parameter docs
            parameter_list = detailed_description.find(
                ".//parameterlist[@kind='param']")  # Ensure it's for 'param'
            param_docs = ""
            if parameter_list is not None:
                self.print_if_verbose(
                    f"    Processing parameters (ignoring: {ignored_params})..."
                )
                for i, parameter_item in enumerate(
                        parameter_list.findall("./parameteritem")):
                    name_elem = parameter_item.find(
                        "./parameternamelist/parametername")
                    desc_elem = parameter_item.find(  # Description might be complex
                        "./parameterdescription/para")
                    name = name_elem.text.strip(
                    ) if name_elem is not None and name_elem.text else f'[Param {i+1}]'
                    # Handle potentially complex descriptions (multiple paras, refs, etc.)
                    desc = self._text(desc_elem).strip(
                    ) if desc_elem is not None else 'No description provided'

                    if name not in ignored_params:
                        name = (python_names or {}).get(name, name)
                        param_docs += f"{name}: {desc}\n"
                        self.print_if_verbose(f"      Param: {name} - {desc}")
                    else:
                        self.print_if_verbose(
                            f"      Ignoring documented param: {name}")

            if param_docs:
                if has_content:
                    docstring += "\n\nArgs:\n"  # Sphinx style
                else:
                    docstring += "Args:\n"
                # Strip trailing newline from last param
                docstring += param_docs.strip()
                has_content = True

            # Add return value docs
            # Doxygen uses simplesect[@kind='return'], potentially nested. Use .//
            return_sect = detailed_description.find(
                ".//simplesect[@kind='return']")
            return_doc = ""
            if return_sect is not None:
                # Find the paragraph text *within* the return section
                return_para = return_sect.find(
                    ".//para")  # Use .// just in case it's nested further
                if return_para is not None:
                    return_text = self._text(return_para).strip()
                    if return_text:
                        return_doc = f"Returns: {return_text}"
                        self.print_if_verbose(f"    Return: {return_text}")

            if return_doc:
                # Decide where to put the newline
                if param_docs:  # If args were present, add newline after them
                    docstring += "\n\n" + return_doc
                elif has_content:  # If brief/detailed paras were present but no args
                    # Potential for different formatting
                    docstring += "\n\n" + return_doc
                else:  # Only return doc is present
                    docstring += return_doc
                has_content = True

        final_docstring = docstring.strip()
        if not final_docstring and not has_content:
            self.print_if_verbose(
                "    No documentation content found in brief/detailed descriptions."
            )
            return ""  # Return empty if no actual documentation was found

        return final_docstring

    def print_if_verbose(self, text: str):
        """
        Print text if the parser is in verbose mode.
        """
        if self._verbose:
            print(text)


if __name__ == "__main__":
    if len(sys.argv) < 4 or len(sys.argv) > 5:
        print(
            "Usage: python xml_parser.py <doxygen_xml_folder> <cpp_class> <cpp_method> <method_args_names (comma-separated)>"
        )
        sys.exit(1)

    parser = XMLDocParser()
    parser._verbose = True
    xml_folder = sys.argv[1]
    cpp_class = sys.argv[2]
    cpp_method = sys.argv[3]
    method_args = []
    if len(sys.argv) == 5 and sys.argv[4]:
        method_args = sys.argv[4].split(",")

    extracted_doc = parser.extract_docstring(xml_folder, cpp_class, cpp_method,
                                             method_args)

    print("\n--- Extracted Docstring ---")
    print(extracted_doc if extracted_doc else "[No documentation found]")
    print("---------------------------")
