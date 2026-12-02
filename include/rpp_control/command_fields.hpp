#pragma once

#include <rpp_schema/rpp_interfaces/FieldListDesc.hpp>

#include <cctype>
#include <string>
#include <utility>

namespace rpp_control
{
// Naming conversions are used while preparing contracts, never during updates.
inline std::string command_field_name(std::string name)
{
  const auto separator = name.find_last_of('.');
  const auto start = separator == std::string::npos ? 0 : separator + 1;
  if (start == name.size() || name.compare(start, 3, "cmd") == 0) {return name;}
  name[start] = static_cast<char>(std::toupper(static_cast<unsigned char>(name[start])));
  name.insert(start, "cmd");
  return name;
}

inline std::string measured_field_name(std::string name)
{
  const auto separator = name.find_last_of('.');
  const auto start = separator == std::string::npos ? 0 : separator + 1;
  if (name.compare(start, 3, "cmd") != 0 || start + 3 == name.size()) {return name;}
  name.erase(start, 3);
  name[start] = static_cast<char>(std::tolower(static_cast<unsigned char>(name[start])));
  return name;
}

inline rpp_schema::rpp_interfaces::FieldListDesc_Native command_fields(
  rpp_schema::rpp_interfaces::FieldListDesc_Native fields)
{
  for (auto & field : fields.fields) {
    field.name = command_field_name(std::move(field.name));
  }
  return fields;
}
}  // namespace rpp_control
