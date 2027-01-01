// Command streetview retrieves a Street View image by coordinate or panorama ID without a key.
package main

import (
	"bytes"
	"encoding/base64"
	"encoding/json"
	"flag"
	"fmt"
	"html"
	"image/jpeg"
	"io"
	"math"
	"net/http"
	"net/url"
	"os"
	"os/exec"
	"runtime"
	"strconv"
	"strings"
	"time"
)

const (
	searchURL = "https://maps.googleapis.com/$rpc/google.internal.maps.mapsjs.v1.MapsJsInternalService/SingleImageSearch"
	pixelsURL = "https://streetviewpixels-pa.googleapis.com/v1/"
)

func main() {
	pano := flag.String("pano", "", "panorama ID")
	at := flag.String("at", "", "latitude,longitude for the nearest panorama")
	radius := flag.Int("radius", 50, "coordinate search radius in metres")
	heading := flag.Int("heading", 0, "camera bearing clockwise from north in degrees")
	pitch := flag.Int("pitch", 0, "camera elevation in degrees")
	fov := flag.Int("fov", 90, "horizontal field of view in degrees")
	open := flag.Bool("open", false, "open the raw tile or coordinate view in the default browser")
	grid := flag.Bool("html", false, "download tiles and print a self-contained HTML grid (zoom 1–3)")
	view := flag.String("image", "", "save the camera view as a new 1024×576 JPEG")
	out := flag.String("tile", "", "save a raw JPEG tile to a new file")
	x := flag.Int("x", 0, "tile column")
	y := flag.Int("y", 0, "tile row")
	zoom := flag.Int("zoom", 2, "tile zoom (0–5)")
	flag.Parse()

	if flag.NArg() != 0 || (*pano == "" && *at == "") {
		flag.Usage()
		os.Exit(2)
	}
	downloadImage := false
	for _, selected := range []bool{*view != "", *out != "", *grid} {
		if !selected {
			continue
		}
		if *open || downloadImage {
			fail("choose only one of -open, -image, -tile or -html")
		}
		downloadImage = true
	}
	if *radius < 1 {
		fail("expected a positive search radius in metres")
	}
	if *heading < -180 || *heading > 360 || *pitch < -90 || *pitch > 90 || *fov < 10 || *fov > 100 {
		fail("expected heading -180..360, pitch -90..90 and fov 10..100")
	}
	if *zoom < 0 || *zoom > 5 || (*grid && (*zoom < 1 || *zoom > 3)) {
		fail("expected zoom 0..5 for tiles or 1..3 for -html")
	}
	cols := 1 << *zoom
	rows := (cols + 1) / 2
	if !*grid && *view == "" && (*x < 0 || *y < 0 || *x >= cols || *y >= rows) {
		fail("tile outside zoom grid")
	}

	q := url.Values{"api": {"1"}, "map_action": {"pano"}}
	if *at != "" {
		target, err := parsePoint(*at)
		if err != nil {
			fail(err)
		}
		q.Set("viewpoint", target.String())
		// Keep link-only invocations local. An explicit panorama ID takes precedence.
		if *pano == "" && downloadImage {
			match, err := findPanorama(searchURL, target, *radius)
			if err != nil {
				fail(err)
			}
			*pano = match.id
			fmt.Fprintln(os.Stderr, "Street View camera at", match.camera)
		}
	}
	if *pano != "" {
		q.Set("pano", *pano)
	}
	q.Set("heading", strconv.Itoa(*heading))
	q.Set("pitch", strconv.Itoa(*pitch))
	q.Set("fov", strconv.Itoa(*fov))
	maps := "https://www.google.com/maps/@?" + q.Encode()
	if *grid {
		printGrid(maps, *pano, *zoom, cols, rows)
		return
	}
	fmt.Println(maps)
	u, path := maps, *out
	if *view != "" {
		u, path = imageURL(*pano, *heading, *pitch, *fov), *view
	} else if *pano != "" {
		u = tileURL(*pano, *x, *y, *zoom)
	}
	if u != maps {
		fmt.Println(u)
	}
	if *open {
		openBrowser(u)
	}
	if path != "" {
		if err := download(u, path); err != nil {
			fail(err)
		}
	}
}

func printGrid(maps, pano string, zoom, cols, rows int) {
	var page strings.Builder
	fmt.Fprintf(&page, `<!doctype html><meta charset="utf-8"><meta name="viewport" content="width=device-width">
<title>Street View tiles</title>
<style>body{background:#17191b;color:white;font:16px system-ui}a{color:#91cbff}main{display:grid;grid-template-columns:repeat(%d,minmax(0,1fr))}img{display:block;width:100%%;aspect-ratio:1}</style>
<p><a href="%s">Open in Google Maps</a> · Select a tile to open it directly.</p><main>`, cols, html.EscapeString(maps))
	for row := 0; row < rows; row++ {
		for col := 0; col < cols; col++ {
			u := tileURL(pano, col, row, zoom)
			data, err := fetchJPEG(u)
			if err != nil {
				fail(fmt.Errorf("tile %d,%d: %w", col, row, err))
			}
			fmt.Fprintf(&page, `<a href="%s"><img src="data:image/jpeg;base64,%s" alt="Tile %d,%d"></a>`,
				html.EscapeString(u), base64.StdEncoding.EncodeToString(data), col, row)
		}
	}
	fmt.Println(page.String(), "</main>")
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
	return pixelsURL + "tile?" + params.Encode()
}

func imageURL(pano string, heading, pitch, fov int) string {
	// Maps uses positive pitch for up, the thumbnail endpoint uses it for down.
	params := url.Values{"cb_client": {"maps_sv.tactile"}, "panoid": {pano},
		"w": {"1024"}, "h": {"576"}, "yaw": {strconv.Itoa((heading + 360) % 360)},
		"pitch": {strconv.Itoa(-pitch)}, "thumbfov": {strconv.Itoa(fov)}}
	return pixelsURL + "thumbnail?" + params.Encode()
}

type point struct{ lat, lon float64 }

func (p point) String() string { return fmt.Sprintf("%g,%g", p.lat, p.lon) }
func (p point) valid() bool {
	return p.lat >= -90 && p.lat <= 90 && p.lon >= -180 && p.lon <= 180
}

func parsePoint(s string) (point, error) {
	a, b, _ := strings.Cut(s, ",")
	lat, errLat := strconv.ParseFloat(strings.TrimSpace(a), 64)
	lon, errLon := strconv.ParseFloat(strings.TrimSpace(b), 64)
	p := point{lat, lon}
	if errLat != nil || errLon != nil || !p.valid() {
		return point{}, fmt.Errorf("expected -at latitude,longitude")
	}
	return p, nil
}

type panorama struct {
	id     string
	camera point
}

func findPanorama(endpoint string, p point, radius int) (panorama, error) {
	// Maps SingleImageSearch uses positional JSON. Request Google imagery (2)
	// and the camera position (4), without neighbours or historical imagery.
	body := fmt.Sprintf(`[["apiv3"],[[null,null,%g,%g],%d],[null,null,null,null,null,null,null,null,[2],null,[[[2,true,2]]]],[[4]]]`, p.lat, p.lon, radius)
	req, err := http.NewRequest(http.MethodPost, endpoint, strings.NewReader(body))
	if err != nil {
		return panorama{}, err
	}
	req.Header.Set("Content-Type", "application/json+protobuf")
	req.Header.Set("Accept", "application/json+protobuf")
	data, err := request(req)
	if err != nil {
		return panorama{}, fmt.Errorf("panorama search: %w", err)
	}
	match, err := parsePanorama(data, radius)
	// A successful search can still put the camera on a distant street.
	// Check the returned coordinates before fetching a comparison image.
	if err == nil && p.distance(match.camera) > float64(radius) {
		return panorama{}, fmt.Errorf("no Street View panorama within %d m (returned camera too far away)", radius)
	}
	return match, err
}

func (p point) distance(q point) float64 {
	const rad = math.Pi / 180
	lat := math.Sin((q.lat - p.lat) * rad / 2)
	lon := math.Sin((q.lon - p.lon) * rad / 2)
	h := lat*lat + math.Cos(p.lat*rad)*math.Cos(q.lat*rad)*lon*lon
	return 2 * 6371000 * math.Asin(math.Sqrt(math.Min(1, h)))
}

func parsePanorama(data []byte, radius int) (panorama, error) {
	var reply []any
	if err := json.Unmarshal(data, &reply); err != nil {
		return panorama{}, fmt.Errorf("invalid panorama response: %w", err)
	}
	// Only read the primary match. Missing or changed fields must not be
	// mistaken for success or for coordinates at 0,0.
	field := func(path ...int) any {
		var v any = reply
		for _, i := range path {
			a, _ := v.([]any)
			if i >= len(a) {
				return nil
			}
			v = a[i]
		}
		return v
	}
	code, ok := field(0, 0).(float64)
	if !ok {
		return panorama{}, fmt.Errorf("missing panorama search status")
	}
	if code == 5 {
		return panorama{}, fmt.Errorf("no Street View panorama within %d m", radius)
	}
	if code != 0 {
		return panorama{}, fmt.Errorf("panorama search returned status %g", code)
	}
	id, _ := field(1, 1, 1).(string)
	lat, latOK := field(1, 5, 0, 1, 0, 2).(float64)
	lon, lonOK := field(1, 5, 0, 1, 0, 3).(float64)
	camera := point{lat, lon}
	if id == "" || !latOK || !lonOK || !camera.valid() {
		return panorama{}, fmt.Errorf("invalid panorama ID or camera position")
	}
	return panorama{id, camera}, nil
}

func fail(err any) {
	fmt.Fprintln(os.Stderr, "streetview:", err)
	os.Exit(1)
}

func request(req *http.Request) ([]byte, error) {
	// Street View rejects Go's default User-Agent with HTTP 403.
	req.Header.Set("User-Agent", "fsdviz/1.0")
	client := http.Client{Timeout: 15 * time.Second}
	resp, err := client.Do(req)
	if err != nil {
		return nil, err
	}
	defer resp.Body.Close()
	if resp.StatusCode != http.StatusOK {
		return nil, fmt.Errorf("Street View returned %s", resp.Status)
	}
	const limit = 4 << 20
	data, err := io.ReadAll(io.LimitReader(resp.Body, limit+1))
	if err != nil {
		return nil, err
	}
	if len(data) > limit {
		return nil, fmt.Errorf("Street View response exceeds 4 MiB")
	}
	return data, nil
}

func fetchJPEG(endpoint string) ([]byte, error) {
	req, err := http.NewRequest(http.MethodGet, endpoint, nil)
	if err != nil {
		return nil, err
	}
	req.Header.Set("Accept", "image/jpeg")
	data, err := request(req)
	if err != nil {
		return nil, err
	}
	cfg, err := jpeg.DecodeConfig(bytes.NewReader(data))
	if err != nil || cfg.Width > 1024 || cfg.Height > 576 {
		return nil, fmt.Errorf("unexpected image size or format")
	}
	if _, err := jpeg.Decode(bytes.NewReader(data)); err != nil {
		return nil, err
	}
	return data, nil
}

func download(endpoint, path string) error {
	data, err := fetchJPEG(endpoint)
	if err != nil {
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
