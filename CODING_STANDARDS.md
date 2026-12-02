# Coding standards

The code follows the usual limits: files up to 400 lines, functions up to 40 lines, at most three
parameters, a reason next to every constant, no error swallowed. Python is also held to the ROS 2 ament
linters (`colcon test`).

## Where the code departs from them

- **Scene builders in `Assets/Editor/` take more than three parameters.** `ApartmentBuilder.Place`,
  `WallX`, `WallZ`, `Box` and `ApartmentDressing.Rug` are called once per piece of furniture or wall, and
  the calls read as a table of the apartment's layout: model, label, position, facing. Bundling those
  values into a struct would only move the table.
- **`RosLogFilter.LogFormat` takes four.** Its signature is Unity's `ILogHandler` interface.
- **`frontier_explorer` has its own quaternion and grid helpers** instead of using `simlab_agent`'s. It is
  a separate package meant to work on any robot, so it depends on nothing in this repo.
