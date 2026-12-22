// Command streetview prints a keyless Google Maps link or fetches one Street View tile.
package main

import (
	"bytes"
	"flag"
	"fmt"
	"html"
	"image/jpeg"
	"io"
	"net/http"
	"net/url"
	"os"
	"os/exec"
	"runtime"
	"strconv"
	"strings"
	"time"
)

func main() {
	pano := flag.String("pano", "", "panorama ID")
	at := flag.String("at", "", "latitude,longitude for the nearest panorama")
	heading := flag.Int("heading", 0, "camera bearing clockwise from north in degrees")
	pitch := flag.Int("pitch", 0, "camera elevation in degrees")
	fov := flag.Int("fov", 90, "horizontal field of view in degrees")
	open := flag.Bool("open", false, "open the raw tile or coordinate view in the default browser")
	grid := flag.Bool("html", false, "print a browser tile grid (requires -pano, zoom 1–3)")
	out := flag.String("tile", "", "save a raw JPEG tile to a new file (requires -pano)")
	x := flag.Int("x", 0, "tile column")
	y := flag.Int("y", 0, "tile row")
	zoom := flag.Int("zoom", 2, "tile zoom (0–5)")
	flag.Parse()

	if flag.NArg() != 0 || (*pano == "" && *at == "") {
		flag.Usage()
		os.Exit(2)
	}
	if *open && (*grid || *out != "") {
		fail("-open cannot be combined with -html or -tile")
	}
	q := url.Values{"api": {"1"}, "map_action": {"pano"}}
	if *pano != "" {
		q.Set("pano", *pano)
	}
	if *at != "" {
		lat, lon, _ := strings.Cut(*at, ",")
		a, errA := strconv.ParseFloat(lat, 64)
		b, errB := strconv.ParseFloat(lon, 64)
		if errA != nil || errB != nil || !(a >= -90 && a <= 90 && b >= -180 && b <= 180) {
			fail("expected -at latitude,longitude")
		}
		q.Set("viewpoint", *at)
	}
	if *heading < -180 || *heading > 360 || *pitch < -90 || *pitch > 90 || *fov < 10 || *fov > 100 {
		fail("expected heading -180..360, pitch -90..90 and fov 10..100")
	}
	q.Set("heading", strconv.Itoa(*heading))
	q.Set("pitch", strconv.Itoa(*pitch))
	q.Set("fov", strconv.Itoa(*fov))
	maps := "https://www.google.com/maps/@?" + q.Encode()
	if *pano == "" {
		if *grid || *out != "" {
			fail("tiles require -pano")
		}
		fmt.Println(maps)
		if *open {
			openBrowser(maps)
		}
		return
	}
	if *zoom < 0 || *zoom > 5 {
		fail("expected zoom 0..5")
	}
	cols := 1 << *zoom
	rows := (cols + 1) / 2
	if *grid {
		if *out != "" || *zoom < 1 || *zoom > 3 {
			fail("-html requires zoom 1..3 and no -tile")
		}
		fmt.Printf(`<!doctype html><meta charset="utf-8"><meta name="viewport" content="width=device-width">
<title>Street View tiles</title>
<style>body{background:#17191b;color:white;font:16px system-ui}a{color:#91cbff}main{display:grid;grid-template-columns:repeat(%d,minmax(0,1fr))}img{display:block;width:100%%;aspect-ratio:1}</style>
<p><a href="%s">Open in Google Maps</a> · Select a tile to open it directly.</p><main>`, cols, html.EscapeString(maps))
		for row := 0; row < rows; row++ {
			for col := 0; col < cols; col++ {
				u := html.EscapeString(tileURL(*pano, col, row, *zoom))
				fmt.Printf(`<a href="%s"><img src="%s" alt="Tile %d,%d"></a>`, u, u, col, row)
			}
		}
		fmt.Println("</main>")
		return
	}
	if *x < 0 || *y < 0 || *x >= cols || *y >= rows {
		fail("tile outside zoom grid")
	}
	u := tileURL(*pano, *x, *y, *zoom)
	fmt.Println(maps)
	fmt.Println(u)
	if *open {
		openBrowser(u)
	}
	if *out != "" {
		if err := download(u, *out); err != nil {
			fail(err)
		}
	}
}

func openBrowser(link string) {
	var cmd *exec.Cmd
	switch runtime.GOOS {
	case "darwin":
		cmd = exec.Command("open", link)
	case "windows":
		cmd = exec.Command("rundll32.exe", "url.dll,FileProtocolHandler", link)
	case "android":
		cmd = exec.Command("am", "start", "-a", "android.intent.action.VIEW", "-d", link)
	default:
		cmd = exec.Command("xdg-open", link)
	}
	if err := cmd.Run(); err != nil {
		fail(err)
	}
}

func tileURL(pano string, x, y, zoom int) string {
	params := url.Values{"cb_client": {"maps_sv.tactile"}, "panoid": {pano},
		"x": {strconv.Itoa(x)}, "y": {strconv.Itoa(y)}, "zoom": {strconv.Itoa(zoom)}}
	return "https://streetviewpixels-pa.googleapis.com/v1/tile?" + params.Encode()
}

func fail(err any) {
	fmt.Fprintln(os.Stderr, "streetview:", err)
	os.Exit(1)
}

func download(endpoint, path string) error {
	client := http.Client{Timeout: 15 * time.Second}
	resp, err := client.Get(endpoint)
	if err != nil {
		return err
	}
	defer resp.Body.Close()
	if resp.StatusCode != http.StatusOK {
		return fmt.Errorf("tile request returned %s. Open the Maps link above for interactive viewing", resp.Status)
	}
	const limit = 4 << 20
	data, err := io.ReadAll(io.LimitReader(resp.Body, limit+1))
	if err != nil {
		return err
	}
	cfg, err := jpeg.DecodeConfig(bytes.NewReader(data))
	if len(data) > limit || err != nil || cfg.Width > 512 || cfg.Height > 512 {
		return fmt.Errorf("unexpected tile size or format")
	}
	if _, err := jpeg.Decode(bytes.NewReader(data)); err != nil {
		return err
	}
	file, err := os.OpenFile(path, os.O_CREATE|os.O_EXCL|os.O_WRONLY, 0600)
	if err != nil {
		return err
	}
	_, err = file.Write(data)
	if closeErr := file.Close(); err == nil {
		err = closeErr
	}
	if err != nil {
		os.Remove(path)
	}
	return err
}
