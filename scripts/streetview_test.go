package main

import (
	"bytes"
	"image"
	"image/jpeg"
	"net/http"
	"net/http/httptest"
	"os"
	"path/filepath"
	"testing"
)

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
