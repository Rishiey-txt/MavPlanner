"""Approximate survey and return timing from route and FC settings."""
from .mission import distance, survey_duration


def estimate(position, remaining_points, home, waypoint_speed, current_altitude,
             climb_speed, rtl_altitude, rtl_speed, loiter_seconds, land_speed,
             rtl_final_altitude=0):
    survey = survey_duration(remaining_points, waypoint_speed, position)
    if survey is None:
        survey = 0 if position else None
    if survey is None or home is None or not all(v is not None and v > 0 for v in
                                                 (waypoint_speed, climb_speed, land_speed)):
        return survey, None, False
    endpoint = remaining_points[-1] if remaining_points else position
    if endpoint is None:
        return survey, None, False
    altitude = current_altitude or 0
    rtl_height = max(altitude, rtl_altitude or 0)
    climb = max(0, rtl_height - altitude) / climb_speed
    cruise = distance(endpoint, home) / (rtl_speed or waypoint_speed)
    descent = rtl_height / land_speed
    hover = rtl_final_altitude is not None and rtl_final_altitude > 0
    return survey, survey + climb + cruise + max(0, loiter_seconds or 0) + descent, hover
