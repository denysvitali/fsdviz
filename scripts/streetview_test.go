package main

import (
	"bytes"
	"encoding/json"
	"image"
	"image/jpeg"
	"io"
	"net/http"
	"net/http/httptest"
	"net/url"
	"os"
	"path/filepath"
	"strings"
	"testing"
)

func TestCoordinateLookup(t *testing.T) {
	target, err := parsePoint("47.36607, 8.533636")
	if err != nil {
		t.Fatal(err)
	}
	server := httptest.NewServer(http.HandlerFunc(func(w http.ResponseWriter, r *http.Request) {
		if r.Method != http.MethodPost || r.Header.Get("Content-Type") != "application/json+protobuf" || r.URL.RawQuery != "" {
			t.Errorf("unexpected search request: %s %s %v", r.Method, r.URL, r.Header)
		}
		var body []json.RawMessage
		if err := json.NewDecoder(r.Body).Decode(&body); err != nil || len(body) < 2 || string(body[1]) != "[[null,null,47.36607,8.533636],25]" {
			t.Errorf("unexpected coordinate or radius: %s (%v)", body, err)
		}
		io.WriteString(w, `[[0],[[1],[2,"demo"],null,null,null,[[[1],[[null,null,47.3661,8.53365]]]]]]`)
	}))
	defer server.Close()
	got, err := findPanorama(server.URL, target, 25)
	if err != nil || got != (panorama{"demo", point{47.3661, 8.53365}}) {
		t.Fatalf("unexpected match: %+v (%v)", got, err)
	}
}

func TestInvalidCoordinates(t *testing.T) {
	for _, s := range []string{"47", "47,", "47,8,9", "NaN,8", "47,Inf", "-91,8", "47,181"} {
		if _, err := parsePoint(s); err == nil {
			t.Errorf("accepted %q", s)
		}
	}
}

func TestDistantPanorama(t *testing.T) {
	server := httptest.NewServer(http.HandlerFunc(func(w http.ResponseWriter, r *http.Request) {
		io.WriteString(w, `[[0],[[1],[2,"demo"],null,null,null,[[[1],[[null,null,47.3664,8.53365]]]]]]`)
	}))
	defer server.Close()
	if _, err := findPanorama(server.URL, point{47.36607, 8.533636}, 25); err == nil || !strings.Contains(err.Error(), "25 m") {
		t.Errorf("expected to reject a camera more than 25 m away, got %v", err)
	}
}

func TestMissingPanorama(t *testing.T) {
	if _, err := parsePanorama([]byte(`[[5,"generic","Search returned no images."]]`), 15); err == nil || !strings.Contains(err.Error(), "15 m") {
		t.Errorf("expected no coverage in the search radius, got %v", err)
	}
	for _, reply := range []string{`bad json`, `[]`, `[[7]]`, `[[0],null]`, `[[0],[null,[2,"demo"]]]`} {
		if _, err := parsePanorama([]byte(reply), 50); err == nil {
			t.Errorf("accepted %s", reply)
		}
	}
}

func TestCameraView(t *testing.T) {
	u, err := url.Parse(imageURL("demo&id", -90, 15, 70))
	if err != nil {
		t.Fatal(err)
	}
	q := u.Query()
	if q.Get("panoid") != "demo&id" || q.Get("yaw") != "270" || q.Get("pitch") != "-15" || q.Get("thumbfov") != "70" {
		t.Fatal(u)
	}
}

func TestTileURL(t *testing.T) {
	want := "https://streetviewpixels-pa.googleapis.com/v1/tile?cb_client=maps_sv.tactile&panoid=test%26id&x=1&y=0&zoom=2"
	if got := tileURL("test&id", 1, 0, 2); got != want {
		t.Fatal(got)
	}
}

func TestDownload(t *testing.T) {
	var tile bytes.Buffer
	if err := jpeg.Encode(&tile, image.NewGray(image.Rect(0, 0, 512, 512)), nil); err != nil {
		t.Fatal(err)
	}
	server := httptest.NewServer(http.HandlerFunc(func(w http.ResponseWriter, r *http.Request) {
		if r.UserAgent() != "fsdviz/1.0" || r.Header.Get("Accept") != "image/jpeg" {
			t.Errorf("unexpected tile request headers: %v", r.Header)
			http.Error(w, "denied", http.StatusForbidden)
			return
		}
		switch r.URL.Path {
		case "/denied":
			http.Error(w, "denied", 403)
		case "/truncated":
			w.Write(tile.Bytes()[:tile.Len()/2])
		default:
			w.Write(tile.Bytes())
		}
	}))
	defer server.Close()
	path := filepath.Join(t.TempDir(), "tile.jpg")
	for _, suffix := range []string{"/denied", "/truncated"} {
		if download(server.URL+suffix, path) == nil {
			t.Fatal("accepted", suffix)
		}
		if _, err := os.Stat(path); !os.IsNotExist(err) {
			t.Fatal("left a file after", suffix)
		}
	}
	if err := download(server.URL, path); err != nil {
		t.Fatal(err)
	}
	if download(server.URL, path) == nil {
		t.Fatal("overwrote existing tile")
	}
	if data, err := os.ReadFile(path); err != nil || !bytes.Equal(data, tile.Bytes()) {
		t.Fatal("saved tile differs", err)
	}
}
