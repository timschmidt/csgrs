// Negative count validation and native overflow categories across scalar families.
package csgrs

import (
	"errors"
	"strings"
	"testing"
)

// TestNegativeCounts checks every signed count before unsigned conversion.
func TestNegativeCounts(t *testing.T) {
	real, err := RealOne()
	if err != nil {
		t.Fatal(err)
	}
	defer real.Free()
	one := I128FromInt64(1)
	for _, sphere := range []func(int, int) (*TriangleMesh, error){
		func(s, k int) (*TriangleMesh, error) { return TriangleMeshF32Sphere(1, s, k) },
		func(s, k int) (*TriangleMesh, error) { return TriangleMeshF64Sphere(0, s, k) },
		func(s, k int) (*TriangleMesh, error) { return TriangleMeshI128Sphere(one, s, k) },
		func(s, k int) (*TriangleMesh, error) { return TriangleMeshRealSphere(real, s, k) },
	} {
		mesh, err := sphere(-1, 2)
		requireCountFailure(t, "segments", mesh == nil, err)
		mesh, err = sphere(3, -1)
		requireCountFailure(t, "stacks", mesh == nil, err)
	}
	for _, cylinder := range []func() (*TriangleMesh, error){
		func() (*TriangleMesh, error) { return TriangleMeshF32Cylinder(1, 1, -1) },
		func() (*TriangleMesh, error) { return TriangleMeshF64Cylinder(1, 0, -1) },
		func() (*TriangleMesh, error) { return TriangleMeshI128Cylinder(one, one, -1) },
		func() (*TriangleMesh, error) { return TriangleMeshRealCylinder(real, real, -1) },
	} {
		mesh, err := cylinder()
		requireCountFailure(t, "segments", mesh == nil, err)
	}
	for _, circle := range []func() (*CurveRegion, error){
		func() (*CurveRegion, error) { return CurveRegionF32Circle(1, -1) },
		func() (*CurveRegion, error) { return CurveRegionF64Circle(0, -1) },
		func() (*CurveRegion, error) { return CurveRegionI128Circle(one, -1) },
		func() (*CurveRegion, error) { return CurveRegionRealCircle(real, -1) },
	} {
		region, err := circle()
		requireCountFailure(t, "segments", region == nil, err)
	}
	oversized, err := TriangleMeshF64Sphere(1, int(^uint(0)>>1), 2)
	var status *StatusError
	if oversized != nil || !errors.As(err, &status) || status.Status != 6 {
		t.Fatalf("valid count lost native overflow: %v, %v", oversized, err)
	}
	retry, err := TriangleMeshF64Cylinder(1, -1, 3)
	if err != nil {
		t.Fatal(err)
	}
	defer retry.Free()
	bounds, err := retry.BoundingBoxF64()
	if err != nil || bounds == nil || bounds.mins.z != -1 {
		t.Fatalf("invalid signed-height recovery: %v, %v", bounds, err)
	}
}

// requireCountFailure checks nil publication, the validation category and field.
func requireCountFailure(t *testing.T, field string, absent bool, err error) {
	t.Helper()
	var status *StatusError
	if !absent || !errors.As(err, &status) || status.Status != 4 || !strings.Contains(status.Message, field) {
		t.Fatalf("invalid %s lost its diagnostic or published a handle: %v", field, err)
	}
}
