// Coordinates are WGS84 latitude, longitude. For meshes the third value
// is the model origin in metres above sea level (LN02).
const SWISS_BUILDINGS: Credit = Credit {
    id: "swissbuildings3d", version: "3.0", credit: "© swisstopo",
    url: "https://www.swisstopo.admin.ch/en/landscape-model-swissbuildings3d-3-0-beta",
    license: "https://www.swisstopo.admin.ch/en/terms-of-use-free-geodata-and-geoservices",
};

const CATALOG: &[Site] = &[
    Site {
        name: "Viale Carlo Cattaneo",
        origin: [46.005452, 8.95590, 0.],
        parts: &[Way(309758717)],
        paved: true,
        source: Source::Pavilion,
    },
    Site {
        name: "Lugano Centro",
        origin: [46.00590, 8.95238, 0.],
        parts: &[Way(33137695)],
        paved: false,
        source: Source::Terminal,
    },
    Site {
        name: "LAC Lugano Arte e Cultura",
        origin: [45.99947535, 8.94842451, 273.],
        parts: &[Way(259338174)],
        paved: true,
        source: Source::Obj(include_str!("lac.obj"), &SWISS_BUILDINGS),
    },
    Site {
        name: "Landesmuseum Zürich",
        origin: [47.37925678, 8.54016103, 407.],
        parts: &[Relation(4281153)],
        paved: false,
        source: Source::Obj(include_str!("landesmuseum.obj"), &SWISS_BUILDINGS),
    },
    Site {
        name: "Zürich HB",
        origin: [47.37786205, 8.54021166, 408.],
        parts: &[Relation(5708936), Way(492505576), Way(492505591), Way(492505593), Way(492505606)],
        paved: false,
        source: Source::Obj(include_str!("zuerich-hb.obj"), &SWISS_BUILDINGS),
    },
];
