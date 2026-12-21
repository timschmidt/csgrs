// Bounds absence, placement and error-category regression through the Go wrapper.
package csgrs

import (
	"errors"
	"testing"
)

// TestBoundsAbsenceAndPlacement checks mesh/region empty bounds, empty reuse, cube placement,
// wrong-family rejection even on empty geometry, and invalid constructor status.
func TestBoundsAbsenceAndPlacement(t *testing.T) {
	cube, err := TriangleMeshF64Cube(1)
	if err != nil {
		t.Fatal(err)
	}
	defer cube.Free()
	empty, err := cube.Difference(cube)
	if err != nil {
		t.Fatal(err)
	}
	defer empty.Free()
	bounds, err := empty.BoundingBoxF64()
	if err != nil || bounds != nil {
		t.Fatalf("empty bounds: %v, %v", bounds, err)
	}
	placed, err := empty.Center()
	if err != nil {
		t.Fatal(err)
	}
	defer placed.Free()
	restored, err := placed.Union(cube)
	if err != nil {
		t.Fatal(err)
	}
	defer restored.Free()
	bounds, err = restored.BoundingBoxF64()
	if err != nil || bounds == nil {
		t.Fatalf("restored bounds: %v, %v", bounds, err)
	}
	if bounds.mins.x != 0 || bounds.maxs.x != 1 {
		t.Fatal("wrong cube bounds")
	}
	centered, err := cube.Center()
	if err != nil {
		t.Fatal(err)
	}
	defer centered.Free()
	floated, err := centered.Float()
	if err != nil {
		t.Fatal(err)
	}
	defer floated.Free()
	bounds, err = floated.BoundingBoxF64()
	if err != nil || bounds == nil {
		t.Fatalf("placed bounds: %v, %v", bounds, err)
	}
	if bounds.mins.x != -0.5 || bounds.maxs.x != 0.5 || bounds.mins.z != 0 || bounds.maxs.z != 1 {
		t.Fatal("wrong placed bounds")
	}
	square, err := CurveRegionF64Square(1)
	if err != nil {
		t.Fatal(err)
	}
	defer square.Free()
	removed, err := square.Difference(square)
	if err != nil {
		t.Fatal(err)
	}
	defer removed.Free()
	bounds, err = removed.BoundingBoxF64()
	if err != nil || bounds != nil {
		t.Fatalf("empty curve bounds: %v, %v", bounds, err)
	}
	// A failed scalar-family conversion remains a typed error, not absence.
	_, err = empty.BoundingBoxF32()
	var status *StatusError
	if !errors.As(err, &status) || status.Status != 2 || status.Message == "" {
		t.Fatalf("missing wrong-family diagnostic: %v", err)
	}
	failed, err := TriangleMeshF64Cube(-1)
	if failed != nil || !errors.As(err, &status) || status.Status != 4 {
		t.Fatalf("invalid constructor: %v, %v", failed, err)
	}
}

// TestRealBoundsOwnership checks both release and transfer of the six independent
// endpoints after the source geometry dies. A cleared box may be released again.
func TestRealBoundsOwnership(t *testing.T) {
	one, err := RealOne()
	if err != nil {
		t.Fatal(err)
	}
	defer one.Free()
	two, err := RealFromF64(2)
	if err != nil {
		t.Fatal(err)
	}
	defer two.Free()
	three, err := RealFromF64(3)
	if err != nil {
		t.Fatal(err)
	}
	defer three.Free()
	mesh, err := TriangleMeshRealCuboid(one, two, three)
	if err != nil {
		t.Fatal(err)
	}
	box, err := mesh.BoundingBoxReal()
	mesh.Free()
	if err != nil || box == nil {
		t.Fatalf("cuboid bounds: %v, %v", box, err)
	}
	defer FreeAabb3Real(box)
	mins, maxs := TakeAabb3Real(box)
	if *box != (Aabb3Real{}) {
		t.Fatal("transfer left dangling pointers")
	}
	FreeAabb3Real(box)
	for axis := range mins {
		defer mins[axis].Free()
		defer maxs[axis].Free()
		if value, err := mins[axis].ToF64(); err != nil || value != 0 {
			t.Fatalf("minimum %d: %v, %v", axis, value, err)
		}
		if value, err := maxs[axis].ToF64(); err != nil || value != float64(axis+1) {
			t.Fatalf("maximum %d: %v, %v", axis, value, err)
		}
	}
	if lo, hi := TakeAabb3Real(box); lo != [3]*Real{} || hi != [3]*Real{} {
		t.Fatal("second transfer manufactured owners")
	}
	region, err := CurveRegionRealSquare(maxs[0])
	if err != nil {
		t.Fatal(err)
	}
	bounds, err := region.BoundingBoxReal()
	region.Free()
	if err != nil || bounds == nil || bounds.maxs.z == nil {
		t.Fatalf("square bounds: %v, %v", bounds, err)
	}
	FreeAabb3Real(bounds)
	if *bounds != (Aabb3Real{}) {
		t.Fatal("free left dangling pointers")
	}
	FreeAabb3Real(bounds)
	empty, err := TriangleMeshRealCube(mins[0])
	if err != nil {
		t.Fatal(err)
	}
	defer empty.Free()
	absent, err := empty.BoundingBoxReal()
	if err != nil || absent != nil {
		t.Fatalf("empty bounds: %v, %v", absent, err)
	}
	FreeAabb3Real(absent)
	if lo, hi := TakeAabb3Real(absent); lo != [3]*Real{} || hi != [3]*Real{} {
		t.Fatal("absent bounds manufactured owners")
	}
	wrong, err := CurveRegionF64Square(0)
	if err != nil {
		t.Fatal(err)
	}
	defer wrong.Free()
	var status *StatusError
	if box, err := wrong.BoundingBoxReal(); box != nil || !errors.As(err, &status) || status.Status != 2 {
		t.Fatalf("wrong family: %v, %v", box, err)
	}
}
