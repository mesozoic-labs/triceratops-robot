# Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
# SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
# SPDX-License-Identifier: CERN-OHL-P-2.0

"""Shaded pictures of assemblies for the build guide. Needs a display: on a server use `xvfb-run -a python -m ...`."""

from __future__ import annotations

from collections.abc import Callable
from pathlib import Path

import cadquery as cq
import numpy as np
import vtk
from vtk.util.numpy_support import numpy_to_vtk, numpy_to_vtkIdTypeArray

# One colour per kind of thing. `new` marks what an assembly step adds.
COLOURS = {"mill": "#b8c4d0", "turn": "#9aa7b4", "cut": "#c9d2da", "rout": "#c9d2da", "print": "#e0a15a",
           "cast": "#4a4f57", "hand": "#dcc297", "drive": "#3c4450",
           "bought": "#d8d0b8", "screw": "#6f7780", "new": "#2f7fd1", "old": "#d5d9dd"}


def _poly(shape: cq.Shape, tolerance: float) -> vtk.vtkPolyData:
    points, triangles = shape.tessellate(tolerance, 0.2)
    data = vtk.vtkPolyData()
    vertices = vtk.vtkPoints()
    vertices.SetData(numpy_to_vtk(np.array([p.toTuple() for p in points]), deep=True))
    cells = np.hstack([np.full((len(triangles), 1), 3), np.array(triangles)]).astype(np.int64)
    array = vtk.vtkCellArray()
    array.SetCells(len(triangles), numpy_to_vtkIdTypeArray(cells.ravel(), deep=True))
    data.SetPoints(vertices)
    data.SetPolys(array)
    return data


def _rgb(colour: str) -> tuple[float, float, float]:
    return tuple(int(colour[i:i + 2], 16) / 255 for i in (1, 3, 5))


def render(items: list[tuple[cq.Shape, str]], path: str | Path, *, eye: tuple[float, float, float] = (1, -1.4, 0.8),
           up: tuple[float, float, float] = (0, 0, 1), size: tuple[int, int] = (1600, 1200), zoom: float = 1.0,
           opacity: dict[int, float] | None = None, labels: list[tuple[str, tuple[float, float, float]]] = (),
           tolerance: float = 0.15) -> Callable[[tuple[float, float, float]], tuple[float, float]]:
    """items: (shape in place, colour name or #rrggbb). eye: direction from the object to the camera.

    Returns a function that gives the pixel (right, down) where a point of the assembly is in the picture.
    cad/common/callouts.py uses it.
    """
    renderer = vtk.vtkRenderer()
    renderer.SetBackground(1, 1, 1)
    for n, (shape, colour) in enumerate(items):
        data = _poly(shape, tolerance)
        clean = vtk.vtkCleanPolyData()
        clean.SetInputData(data)
        normals = vtk.vtkPolyDataNormals()
        normals.SetInputConnection(clean.GetOutputPort())
        normals.SetFeatureAngle(30)
        normals.SplittingOn()
        mapper = vtk.vtkPolyDataMapper()
        mapper.SetInputConnection(normals.GetOutputPort())
        actor = vtk.vtkActor()
        actor.SetMapper(mapper)
        actor.GetProperty().SetColor(*_rgb(COLOURS.get(colour, colour)))
        actor.GetProperty().SetSpecular(0.25)
        actor.GetProperty().SetSpecularPower(30)
        actor.GetProperty().SetAmbient(0.25)
        actor.GetProperty().SetOpacity((opacity or {}).get(n, 1.0))
        renderer.AddActor(actor)
        edges = vtk.vtkFeatureEdges()
        edges.SetInputConnection(clean.GetOutputPort())
        edges.SetFeatureAngle(30)
        edges.ColoringOff()
        line = vtk.vtkPolyDataMapper()
        line.SetInputConnection(edges.GetOutputPort())
        line.ScalarVisibilityOff()
        wire = vtk.vtkActor()
        wire.SetMapper(line)
        wire.GetProperty().SetColor(0.12, 0.14, 0.17)
        wire.GetProperty().SetLineWidth(1.6)
        wire.GetProperty().SetOpacity((opacity or {}).get(n, 1.0))
        renderer.AddActor(wire)
    for text, at in labels:
        label = vtk.vtkBillboardTextActor3D()
        label.SetInput(text)
        label.SetPosition(*at)
        prop = label.GetTextProperty()
        prop.SetFontSize(30)
        prop.SetColor(0.05, 0.05, 0.05)
        prop.SetBackgroundColor(1, 1, 1)
        prop.SetBackgroundOpacity(0.8)
        prop.SetJustificationToCentered()
        renderer.AddActor(label)
    light = vtk.vtkLightKit()
    light.AddLightsToRenderer(renderer)
    window = vtk.vtkRenderWindow()
    window.SetOffScreenRendering(1)
    window.SetSize(*size)
    window.SetMultiSamples(8)
    window.AddRenderer(renderer)
    camera = renderer.GetActiveCamera()
    camera.ParallelProjectionOn()
    camera.SetFocalPoint(0, 0, 0)
    camera.SetPosition(*eye)
    camera.SetViewUp(*up)
    renderer.ResetCamera()
    camera.Zoom(1.1 * zoom)
    renderer.ResetCameraClippingRange()
    window.Render()
    grab = vtk.vtkWindowToImageFilter()
    grab.SetInput(window)
    grab.ReadFrontBufferOff()
    grab.Update()
    writer = vtk.vtkPNGWriter()
    writer.SetFileName(str(path))
    writer.SetInputConnection(grab.GetOutputPort())
    writer.Write()
    width, height = size
    lens = camera.GetCompositeProjectionTransformMatrix(width / height, -1, 1)
    matrix = np.array([[lens.GetElement(i, j) for j in range(4)] for i in range(4)])

    def pixel(at: tuple[float, float, float]) -> tuple[float, float]:
        x, y, _, w = matrix @ (*at, 1.0)
        return (x / w + 1) / 2 * width, (1 - y / w) / 2 * height

    return pixel
