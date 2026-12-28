import { describe, expect, it } from "vitest";
import { buildPlan, plan } from "./maps-plan.mjs";

const parts = (name) => ({ "ch-big": 3, "ch-lugano": 1 })[name] ?? (() => { throw Error(`No ${name}`); })();
const says = (...messages) => plan({ messages }, parts);

describe("maps-plan", () => {
  it("publishes what a commit asks for, big regions in parts", () => {
    expect(says("Build the south\n\nMaps: publish ch-big ch-lugano\n\nCo-Authored-By: X <x@y>", "Other")).toEqual({
      jobs: ["ch-big@1/3", "ch-big@2/3", "ch-big@3/3", "ch-lugano"], drop: [], publish: true, rollback: "",
    });
    expect(says("a\n\nMaps: publish ch-lugano", "b\n\nMaps: publish ch-lugano\nMaps: drop ch-big")).toMatchObject({ jobs: ["ch-lugano"], drop: ["ch-big"], publish: true });
  });

  it("plans the Slovenian toll corridor with its dated extract without publishing", () => {
    const result = buildPlan({ regions: ["si-hrusica"] });
    expect(result).toMatchObject({ jobs: ["si-hrusica"], publish: false });
    expect(result.extracts).toEqual([
      expect.stringMatching(/^[a-f0-9]{32} https:\/\/download\.geofabrik\.de\/europe\/slovenia\/slovenia-\d{6}\.osm\.pbf$/),
    ]);
  });

  it("shares one download across parts while keeping separate country extracts", () => {
    const { jobs, extracts } = buildPlan({ regions: ["ch-ticino-south", "si-hrusica"] });
    expect(jobs.length).toBeGreaterThan(2);
    expect(jobs).toContain("si-hrusica");
    expect(extracts).toHaveLength(2);
  });

  it("does nothing for ordinary commits", () => {
    for (const text of ["Fix maps", "Say how Maps: publish works", "  Maps: publish ch-lugano", ""]) expect(says(text)).toMatchObject({ jobs: [], publish: false });
  });

  it("packs an existing release without rebuilding a region", () => {
    expect(says("Repackage the current snapshot\n\nMaps: pack")).toEqual({ jobs: [], drop: [], publish: true, rollback: "" });
    expect(() => says("Maps: pack ch-test")).toThrow();
  });

  it("rolls back alone", () => {
    expect(says("Maps: rollback 2a80fc209963c844e354")).toEqual({ jobs: [], drop: [], publish: true, rollback: "2a80fc209963c844e354" });
    expect(() => says("Maps: rollback 2a80fc209963c844e354\nMaps: publish ch-lugano")).toThrow();
  });

  it("refuses what could end up in a shell or doesn't exist", () => {
    for (const line of ["publish ch-lugano;id", "publish $(id)", "publish ../x", "rollback x", "publish ch-nowhere", "erase ch-big"]) expect(() => says(`Maps: ${line}`)).toThrow();
  });
});
