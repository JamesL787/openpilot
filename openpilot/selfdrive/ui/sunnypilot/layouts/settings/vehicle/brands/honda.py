"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
from opendbc.sunnypilot.car.honda.clarity_angle.mode import ANGLE_MODE_PARAM, has_angle_eps
from openpilot.selfdrive.ui.sunnypilot.layouts.settings.vehicle.brands.base import BrandSettings
from openpilot.selfdrive.ui.ui_state import ui_state
from openpilot.system.ui.lib.multilang import tr
from openpilot.system.ui.sunnypilot.widgets.list_view import toggle_item_sp


class HondaSettings(BrandSettings):
  def __init__(self):
    super().__init__()
    self.clarity_angle_mode = toggle_item_sp(tr("Clarity Angle Steering"), "", param=ANGLE_MODE_PARAM)
    self.items = [self.clarity_angle_mode]

  def update_settings(self):
    # only on the angle-capable EPS firmware
    self.clarity_angle_mode.set_visible(ui_state.CP is not None and has_angle_eps(ui_state.CP))

    desc = tr("Steers by wheel angle instead of torque. Applies the next time the vehicle starts. " +
              "Torque-only steering settings, such as Neural Network Lateral Control, are turned off.")
    if not ui_state.is_offroad():
      disabled_msg = tr("Enable \"Always Offroad\" in Device panel, or turn vehicle off to toggle.")
      desc = f"<b>{disabled_msg}</b><br><br>{desc}"
    self.clarity_angle_mode.set_description(desc)
    self.clarity_angle_mode.action_item.set_enabled(ui_state.is_offroad())
