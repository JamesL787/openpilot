"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
from opendbc.sunnypilot.car.honda.values_ext import HondaFlagsSP
from openpilot.selfdrive.ui.sunnypilot.layouts.settings.vehicle.brands.base import BrandSettings
from openpilot.selfdrive.ui.ui_state import ui_state
from openpilot.system.ui.lib.multilang import tr
from openpilot.system.ui.sunnypilot.widgets.list_view import toggle_item_sp


class HondaSettings(BrandSettings):
  def __init__(self):
    super().__init__()
    self.eps_angle_toggle = toggle_item_sp(tr("EPS Angle Steering (Alpha)"), "", param="HondaEpsAngleMode")
    self.items = [self.eps_angle_toggle]

  def update_settings(self):
    has_eps_angle = ui_state.CP_SP is not None and bool(ui_state.CP_SP.flags & HondaFlagsSP.EPS_ANGLE)
    self.eps_angle_toggle.set_visible(has_eps_angle)

    desc = tr("sunnypilot will steer to an angle instead of a torque. Only for vehicles with angle firmware installed on the EPS. " +
              "This is an alpha feature. Use at your own risk.")
    if not ui_state.is_offroad():
      disabled_msg = tr("Enable \"Always Offroad\" in Device panel, or turn vehicle off to toggle.")
      desc = f"<b>{disabled_msg}</b><br><br>{desc}"
    self.eps_angle_toggle.set_description(desc)
    self.eps_angle_toggle.action_item.set_enabled(ui_state.is_offroad())
