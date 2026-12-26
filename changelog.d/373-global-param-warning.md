- **Fixed:** `check` treats an undeclared global parameter (`SetParameter`,
  `<set_parameter>`) as a warning, as it already did an undeclared `/**` key
  (#373). A global reaches every node in its scope, and rclcpp ignores an
  override a node never declares. A value addressed to the node by name is
  still an error, and so is a global of the wrong type. Composable nodes now
  carry their globals as `ParamSource::Global`.
