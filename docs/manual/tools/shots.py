"""The manual's pictures. render() is called once with every part of the robot (name -> mesh).

shot(parts, out, old=..., new=[(patterns, lift, shift, arrows)], view=..., labels=...) draws one picture:
`old` parts are already there (pale), `new` parts are added in this step (coloured, moved by `lift`
millimetres and joined to their place by an arrow). Patterns are shell globs over part names.
Print the names once with:  print(sorted(P))
"""
import os

from scene import shot

VIEW = (1, -1.3, 0.8)       # camera direction: from the front right, a little above


def render(P, out, root):
    o = lambda n: os.path.join(out, n + ".png")
    shot(P, o("hero"), old="*", pale=False, view=VIEW, size=(1700, 1250))                 # cover
    shot(P, o("map"), old="*", pale=False, view=VIEW, size=(1700, 1500))                  # TODO explode the sub-assemblies
    shot(P, o("part-base"), old="base_1", pale=False, view=VIEW, size=(700, 600))         # one per catalogue picture
    shot(P, o("a1"), old="base_1", new=[("TODO_part_*", (0, 0, 40))], view=VIEW, size=(1500, 1050))
