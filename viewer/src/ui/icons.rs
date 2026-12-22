//! Tabler icons (MIT, @tabler/icons-react 3.57.0) used by the replay UI: the
//! same markup and `tabler-icon-<name>` classes the CSS targets.

/// One icon: kebab name (class suffix), filled or outlined, inner SVG.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Icon {
    pub name: &'static str,
    pub filled: bool,
    pub body: &'static str,
}

pub const ARROW_BEAR_LEFT: Icon = Icon {
    name: "arrow-bear-left",
    filled: false,
    body: r#"<path d="M13 3h-5v5"/><path d="M8 3l7.536 7.536a5 5 0 0 1 1.464 3.534v6.93"/>"#,
};
pub const ARROW_BEAR_RIGHT: Icon = Icon {
    name: "arrow-bear-right",
    filled: false,
    body: r#"<path d="M12 3h5v5"/><path d="M17 3l-7.536 7.536a5 5 0 0 0 -1.464 3.534v6.93"/>"#,
};
pub const ARROW_BIG_LEFT_FILLED: Icon = Icon {
    name: "arrow-big-left-filled",
    filled: true,
    body: r#"<path d="M9.586 4l-6.586 6.586a2 2 0 0 0 0 2.828l6.586 6.586a2 2 0 0 0 2.18 .434l.145 -.068a2 2 0 0 0 1.089 -1.78v-2.586h7a2 2 0 0 0 2 -2v-4l-.005 -.15a2 2 0 0 0 -1.995 -1.85l-7 -.001v-2.585a2 2 0 0 0 -3.414 -1.414z"/>"#,
};
pub const ARROW_BIG_RIGHT_FILLED: Icon = Icon {
    name: "arrow-big-right-filled",
    filled: true,
    body: r#"<path d="M12.089 3.634a2 2 0 0 0 -1.089 1.78l-.001 2.586h-6.999a2 2 0 0 0 -2 2v4l.005 .15a2 2 0 0 0 1.995 1.85l6.999 -.001l.001 2.587a2 2 0 0 0 3.414 1.414l6.586 -6.586a2 2 0 0 0 0 -2.828l-6.586 -6.586a2 2 0 0 0 -2.18 -.434l-.145 .068z"/>"#,
};
pub const ARROWS_DIAGONAL: Icon = Icon {
    name: "arrows-diagonal",
    filled: false,
    body: r#"<path d="M16 4l4 0l0 4"/><path d="M14 10l6 -6"/><path d="M8 20l-4 0l0 -4"/><path d="M4 20l6 -6"/>"#,
};
pub const BOX: Icon = Icon {
    name: "box",
    filled: false,
    body: r#"<path d="M12 3l8 4.5l0 9l-8 4.5l-8 -4.5l0 -9l8 -4.5"/><path d="M12 12l8 -4.5"/><path d="M12 12l0 9"/><path d="M12 12l-8 -4.5"/>"#,
};
pub const CAMERA: Icon = Icon {
    name: "camera",
    filled: false,
    body: r#"<path d="M5 7h1a2 2 0 0 0 2 -2a1 1 0 0 1 1 -1h6a1 1 0 0 1 1 1a2 2 0 0 0 2 2h1a2 2 0 0 1 2 2v9a2 2 0 0 1 -2 2h-14a2 2 0 0 1 -2 -2v-9a2 2 0 0 1 2 -2"/><path d="M9 13a3 3 0 1 0 6 0a3 3 0 0 0 -6 0"/>"#,
};
pub const CAR: Icon = Icon {
    name: "car",
    filled: false,
    body: r#"<path d="M5 17a2 2 0 1 0 4 0a2 2 0 1 0 -4 0"/><path d="M15 17a2 2 0 1 0 4 0a2 2 0 1 0 -4 0"/><path d="M5 17h-2v-6l2 -5h9l4 5h1a2 2 0 0 1 2 2v4h-2m-4 0h-6m-6 -6h15m-6 0v-5"/>"#,
};
pub const CHEVRON_DOWN: Icon = Icon {
    name: "chevron-down",
    filled: false,
    body: r#"<path d="M6 9l6 6l6 -6"/>"#,
};
pub const CHEVRON_LEFT: Icon = Icon {
    name: "chevron-left",
    filled: false,
    body: r#"<path d="M15 6l-6 6l6 6"/>"#,
};
pub const CHEVRON_RIGHT: Icon = Icon {
    name: "chevron-right",
    filled: false,
    body: r#"<path d="M9 6l6 6l-6 6"/>"#,
};
pub const DEVICE_TABLET: Icon = Icon {
    name: "device-tablet",
    filled: false,
    body: r#"<path d="M5 4a1 1 0 0 1 1 -1h12a1 1 0 0 1 1 1v16a1 1 0 0 1 -1 1h-12a1 1 0 0 1 -1 -1v-16"/><path d="M11 17a1 1 0 1 0 2 0a1 1 0 0 0 -2 0"/>"#,
};
pub const DOWNLOAD: Icon = Icon {
    name: "download",
    filled: false,
    body: r#"<path d="M4 17v2a2 2 0 0 0 2 2h12a2 2 0 0 0 2 -2v-2"/><path d="M7 11l5 5l5 -5"/><path d="M12 4l0 12"/>"#,
};
pub const DRONE: Icon = Icon {
    name: "drone",
    filled: false,
    body: r#"<path d="M10 10h4v4h-4l0 -4"/><path d="M10 10l-3.5 -3.5"/><path d="M9.96 6a3.5 3.5 0 1 0 -3.96 3.96"/><path d="M14 10l3.5 -3.5"/><path d="M18 9.96a3.5 3.5 0 1 0 -3.96 -3.96"/><path d="M14 14l3.5 3.5"/><path d="M14.04 18a3.5 3.5 0 1 0 3.96 -3.96"/><path d="M10 14l-3.5 3.5"/><path d="M6 14.04a3.5 3.5 0 1 0 3.96 3.96"/>"#,
};
pub const EYE: Icon = Icon {
    name: "eye",
    filled: false,
    body: r#"<path d="M10 12a2 2 0 1 0 4 0a2 2 0 0 0 -4 0"/><path d="M21 12c-2.4 4 -5.4 6 -9 6c-3.6 0 -6.6 -2 -9 -6c2.4 -4 5.4 -6 9 -6c3.6 0 6.6 2 9 6"/>"#,
};
pub const EYE_OFF: Icon = Icon {
    name: "eye-off",
    filled: false,
    body: r#"<path d="M10.585 10.587a2 2 0 0 0 2.829 2.828"/><path d="M16.681 16.673a8.717 8.717 0 0 1 -4.681 1.327c-3.6 0 -6.6 -2 -9 -6c1.272 -2.12 2.712 -3.678 4.32 -4.674m2.86 -1.146a9.055 9.055 0 0 1 1.82 -.18c3.6 0 6.6 2 9 6c-.666 1.11 -1.379 2.067 -2.138 2.87"/><path d="M3 3l18 18"/>"#,
};
pub const FOCUS_2: Icon = Icon {
    name: "focus-2",
    filled: false,
    body: r#"<path d="M11.5 12a.5 .5 0 1 0 1 0a.5 .5 0 1 0 -1 0" fill="currentColor"/><path d="M5 12a7 7 0 1 0 14 0a7 7 0 1 0 -14 0"/><path d="M12 3l0 2"/><path d="M3 12l2 0"/><path d="M12 19l0 2"/><path d="M19 12l2 0"/>"#,
};
pub const FOCUS_CENTERED: Icon = Icon {
    name: "focus-centered",
    filled: false,
    body: r#"<path d="M11 12a1 1 0 1 0 2 0a1 1 0 1 0 -2 0"/><path d="M4 8v-2a2 2 0 0 1 2 -2h2"/><path d="M4 16v2a2 2 0 0 0 2 2h2"/><path d="M16 4h2a2 2 0 0 1 2 2v2"/><path d="M16 20h2a2 2 0 0 0 2 -2v-2"/>"#,
};
pub const FOLDER_OPEN: Icon = Icon {
    name: "folder-open",
    filled: false,
    body: r#"<path d="M5 19l2.757 -7.351a1 1 0 0 1 .936 -.649h12.307a1 1 0 0 1 .986 1.164l-.996 5.211a2 2 0 0 1 -1.964 1.625h-14.026a2 2 0 0 1 -2 -2v-11a2 2 0 0 1 2 -2h4l3 3h7a2 2 0 0 1 2 2v2"/>"#,
};
pub const GAUGE: Icon = Icon {
    name: "gauge",
    filled: false,
    body: r#"<path d="M3 12a9 9 0 1 0 18 0a9 9 0 1 0 -18 0"/><path d="M11 12a1 1 0 1 0 2 0a1 1 0 1 0 -2 0"/><path d="M13.41 10.59l2.59 -2.59"/><path d="M7 12a5 5 0 0 1 5 -5"/>"#,
};
pub const MAXIMIZE: Icon = Icon {
    name: "maximize",
    filled: false,
    body: r#"<path d="M4 8v-2a2 2 0 0 1 2 -2h2"/><path d="M4 16v2a2 2 0 0 0 2 2h2"/><path d="M16 4h2a2 2 0 0 1 2 2v2"/><path d="M16 20h2a2 2 0 0 0 2 -2v-2"/>"#,
};
pub const MINIMIZE: Icon = Icon {
    name: "minimize",
    filled: false,
    body: r#"<path d="M15 19v-2a2 2 0 0 1 2 -2h2"/><path d="M15 5v2a2 2 0 0 0 2 2h2"/><path d="M5 15h2a2 2 0 0 1 2 2v2"/><path d="M5 9h2a2 2 0 0 0 2 -2v-2"/>"#,
};
pub const PLAYER_PAUSE: Icon = Icon {
    name: "player-pause",
    filled: false,
    body: r#"<path d="M6 6a1 1 0 0 1 1 -1h2a1 1 0 0 1 1 1v12a1 1 0 0 1 -1 1h-2a1 1 0 0 1 -1 -1l0 -12"/><path d="M14 6a1 1 0 0 1 1 -1h2a1 1 0 0 1 1 1v12a1 1 0 0 1 -1 1h-2a1 1 0 0 1 -1 -1l0 -12"/>"#,
};
pub const PLAYER_PAUSE_FILLED: Icon = Icon {
    name: "player-pause-filled",
    filled: true,
    body: r#"<path d="M9 4h-2a2 2 0 0 0 -2 2v12a2 2 0 0 0 2 2h2a2 2 0 0 0 2 -2v-12a2 2 0 0 0 -2 -2z"/><path d="M17 4h-2a2 2 0 0 0 -2 2v12a2 2 0 0 0 2 2h2a2 2 0 0 0 2 -2v-12a2 2 0 0 0 -2 -2z"/>"#,
};
pub const PLAYER_PLAY_FILLED: Icon = Icon {
    name: "player-play-filled",
    filled: true,
    body: r#"<path d="M6 4v16a1 1 0 0 0 1.524 .852l13 -8a1 1 0 0 0 0 -1.704l-13 -8a1 1 0 0 0 -1.524 .852z"/>"#,
};
pub const PLAYER_SKIP_BACK: Icon = Icon {
    name: "player-skip-back",
    filled: false,
    body: r#"<path d="M20 5v14l-12 -7l12 -7"/><path d="M4 5l0 14"/>"#,
};
pub const PLAYER_SKIP_FORWARD: Icon = Icon {
    name: "player-skip-forward",
    filled: false,
    body: r#"<path d="M4 5v14l12 -7l-12 -7"/><path d="M20 5l0 14"/>"#,
};
pub const PLAYER_STOP_FILLED: Icon = Icon {
    name: "player-stop-filled",
    filled: true,
    body: r#"<path d="M17 4h-10a3 3 0 0 0 -3 3v10a3 3 0 0 0 3 3h10a3 3 0 0 0 3 -3v-10a3 3 0 0 0 -3 -3z"/>"#,
};
pub const ROAD: Icon = Icon {
    name: "road",
    filled: false,
    body: r#"<path d="M4 19l4 -14"/><path d="M16 5l4 14"/><path d="M12 8v-2"/><path d="M12 13v-2"/><path d="M12 18v-2"/>"#,
};
pub const ROAD_SIGN: Icon = Icon {
    name: "road-sign",
    filled: false,
    body: r#"<path d="M13.446 2.6l7.955 7.954a2.045 2.045 0 0 1 0 2.892l-7.955 7.955a2.045 2.045 0 0 1 -2.892 0l-7.955 -7.955a2.045 2.045 0 0 1 0 -2.892l7.955 -7.955a2.045 2.045 0 0 1 2.892 0"/><path d="M9 14v-2c0 -.59 .414 -1 1 -1h5"/><path d="M13 9l2 2l-2 2"/>"#,
};
pub const ROTATE_360: Icon = Icon {
    name: "rotate-360",
    filled: false,
    body: r#"<path d="M12 16h4v4"/><path d="M19.458 11.042c.86 -2.366 .722 -4.58 -.6 -5.9c-2.272 -2.274 -7.185 -1.045 -10.973 2.743c-3.788 3.788 -5.017 8.701 -2.744 10.974c2.227 2.226 6.987 1.093 10.74 -2.515"/>"#,
};
pub const ROUTE: Icon = Icon {
    name: "route",
    filled: false,
    body: r#"<path d="M3 19a2 2 0 1 0 4 0a2 2 0 0 0 -4 0"/><path d="M19 7a2 2 0 1 0 0 -4a2 2 0 0 0 0 4"/><path d="M11 19h5.5a3.5 3.5 0 0 0 0 -7h-8a3.5 3.5 0 0 1 0 -7h4.5"/>"#,
};
pub const STACK_2: Icon = Icon {
    name: "stack-2",
    filled: false,
    body: r#"<path d="M12 4l-8 4l8 4l8 -4l-8 -4"/><path d="M4 12l8 4l8 -4"/><path d="M4 16l8 4l8 -4"/>"#,
};
pub const STEERING_WHEEL: Icon = Icon {
    name: "steering-wheel",
    filled: false,
    body: r#"<path d="M3 12a9 9 0 1 0 18 0a9 9 0 1 0 -18 0"/><path d="M10 12a2 2 0 1 0 4 0a2 2 0 1 0 -4 0"/><path d="M12 14l0 7"/><path d="M10 12l-6.75 -2"/><path d="M14 12l6.75 -2"/>"#,
};
pub const TRAFFIC_LIGHTS: Icon = Icon {
    name: "traffic-lights",
    filled: false,
    body: r#"<path d="M7 7a5 5 0 0 1 5 -5a5 5 0 0 1 5 5v10a5 5 0 0 1 -5 5a5 5 0 0 1 -5 -5l0 -10"/><path d="M11 7a1 1 0 1 0 2 0a1 1 0 1 0 -2 0"/><path d="M11 12a1 1 0 1 0 2 0a1 1 0 1 0 -2 0"/><path d="M11 17a1 1 0 1 0 2 0a1 1 0 1 0 -2 0"/>"#,
};
pub const VIDEO: Icon = Icon {
    name: "video",
    filled: false,
    body: r#"<path d="M15 10l4.553 -2.276a1 1 0 0 1 1.447 .894v6.764a1 1 0 0 1 -1.447 .894l-4.553 -2.276v-4"/><path d="M3 8a2 2 0 0 1 2 -2h8a2 2 0 0 1 2 2v8a2 2 0 0 1 -2 2h-8a2 2 0 0 1 -2 -2l0 -8"/>"#,
};
pub const X: Icon = Icon {
    name: "x",
    filled: false,
    body: r#"<path d="M18 6l-12 12"/><path d="M6 6l12 12"/>"#,
};
