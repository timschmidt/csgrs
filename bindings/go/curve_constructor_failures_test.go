// Planar constructor validation-before-empty and recovery regression.
package csgrs

import (
	"errors"
	"runtime"
	"strings"
	"testing"
)

// TestCurveConstructorFailuresAndRecovery rejects a negative companion dimension and bad
// zero-radius resolution, then checks zero-square bounds absence and valid-square recovery.
func TestCurveConstructorFailuresAndRecovery(t *testing.T) {
	region, err := CurveRegionF64Rectangle(0, -1)
	var status *StatusError
	if region != nil || !errors.As(err, &status) || status.Status != 4 || !strings.Contains(status.Message, "height") {
		t.Fatalf("lost planar construction error: %v, %v", region, err)
	}
	region, err = CurveRegionF64Circle(0, 2)
	if region != nil || !errors.As(err, &status) || status.Status != 4 {
		t.Fatalf("invalid resolution became successful geometry: %v, %v", region, err)
	}
	region, err = CurveRegionF64Square(0)
	if err != nil {
		t.Fatal(err)
	}
	defer region.Free()
	bounds, err := region.BoundingBoxF64()
	if err != nil || bounds != nil {
		t.Fatalf("zero square is not canonical empty: %v, %v", bounds, err)
	}
	valid, err := CurveRegionF64Square(1)
	if err != nil {
		t.Fatal(err)
	}
	defer valid.Free()
	bounds, err = valid.BoundingBoxF64()
	if err != nil || bounds == nil || bounds.maxs.x != 1 {
		t.Fatalf("recovery failed: %v, %v", bounds, err)
	}
}

// TestConcurrentDiagnostics interleaves failures with operations that clear
// the C thread-local diagnostic. Each returned error must own its own text.
func TestConcurrentDiagnostics(t *testing.T) {
	for i := 0; i < 8; i++ {
		t.Run("caller", func(t *testing.T) {
			t.Parallel()
			for attempt := 0; attempt < 64; attempt++ {
				region, err := CurveRegionF64Rectangle(0, -1)
				var height *StatusError
				if region != nil || !errors.As(err, &height) || height.Status != 4 {
					t.Fatalf("invalid height: %v, %v", region, err)
				}
				runtime.Gosched()
				mesh, err := TriangleMeshF64Cube(-1)
				var width *StatusError
				if mesh != nil || !errors.As(err, &width) || width.Status != 4 {
					t.Fatalf("invalid width: %v, %v", mesh, err)
				}
				zero, err := RealZero()
				if err != nil {
					t.Fatal(err)
				}
				zero.Free()
				if !strings.Contains(height.Message, "height") || !strings.Contains(width.Message, "width") {
					t.Fatalf("mismatched diagnostics: height %q, width %q", height.Message, width.Message)
				}
			}
		})
	}
}
