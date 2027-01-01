# CORE bug report

Tested 28 December 2026 against [NYU-Courant-Institute/exactCorelib at e9b4e4af](https://github.com/NYU-Courant-Institute/exactCorelib/tree/e9b4e4af404e657d74741d0e1e6fb18ab19e0838/trunk).
All source paths below are relative to `trunk`. The library probes call
the upstream C++ API directly. The [sphere planner probe](#student-sphere-planner)
uses the bundled student example and is independent of the library.
All probes run without Rust code or a comparison adapter.

On 29 and 30 December 2026 the serial and `quotient` runs reproduced
all 52 individual outcomes at the same revision. The 30 December run
also reproduced F1 and added a [separate resultant probe](#resultant-probe)
for R9.

On 31 December the [separate containment probe](#off-plane-containment)
reproduced four false positives on the same revision (T5). The
[triangle intersection probe](#triangle-intersections) also found a
false hit beyond an edge (T6) and a missed segment of intersection
when the arguments were swapped (T7). Three [coplanar Boolean
queries](#coplanar-triangle-queries) terminated with SIGSEGV (T8).
The serial counts below exclude these probes, the [circle distance
comparison](#circle-distance-conventions) (C3), the [singleton segment
probe](#singleton-segments-off-the-line) (S3),
[rejected segment intersections](#rejected-segment-intersections) (S5),
[spatial reversal and
plane intersections](#spatial-reversal-and-plane-intersections) (S4,
P5 and P6), [parallel and coplanar triangle cuts](#parallel-and-coplanar-triangle-cuts)
(T9 and T10), [bivariate storage](#bivariate-storage) (R10 and R11)
and the student example findings (X1–X2).

**Status at this revision.** On x86-64 Linux with GCC 14.2.0,
the serial reproducer found 40 failed checks and passed four
controls. Several checks exercise the same underlying problem.
A separate allocation probe found a reference count of 1 for two owners.
Three separate template instantiations failed to compile. Two
invalid-input probes exited the calling process. Separate probes
timed out on four arccosines and observed a zero sign with an
escape warning on a positive logarithm. The separate `quotient`
run failed three checks and passed five (R7). The polynomial
probes also cover padding, ownership, integer conversion and
signed overflow.

## Reading the serial results

The 40 failed checks span 20 report IDs. Each ID groups related
assertions and can share a cause with other IDs. Use the ID after
`FAIL` or `PASS` in the output to find the corresponding entry.

| Section | IDs with failures | Failed checks | Passed controls |
| --- | ---: | ---: | ---: |
| [Arithmetic](#arithmetic) | 8 | 17 | 2 |
| [Geometry](#geometry) | 10 | 21 | 1 |
| [Contract questions](#contract-questions) | 2 | 2 | 1 |

L2 and G1 account for the two failures that depend on the intended
contract. Q3 prints an observation without asserting a result.
The separate probes, including the two C1 processes, R7 and R9, are
excluded from this table. See [Reproduction](#reproduction) for
the standalone program and commands.

## Arithmetic

| ID | Input and call | Expected | Observed |
| --- | --- | --- | --- |
| M1 | Rows (0,0,−1), (0,1,0), (1,0,0) | Determinant +1 | `determinant()` and `bareissInverse()` both return 0 |
| M2 | Identity with the first two columns swapped | Determinant −1 | Both return +1 |
| M3 | A with rows (0,1), (2,3) | Determinant −2 and an adjugate B satisfying AB = det(A)I | `bareissInverse` returns 3 and (AB)₀₀ differs from 3 |
| R1 | `res(x²−2, 3)` | 3² = 9 | 3 |
| R2 | `res(x³+2, x²)` | 2² = 4 from the double root at zero | 2 |

**M1–M3.** In `inc/CORE/linearAlgebraT.h` around lines 617–733,
the standalone call requests n−1 steps. Pivot search fails when
the candidate index reaches the step count, before examining the
last column. Elimination tracks a column permutation internally.
The two return paths read a fixed diagonal slot without reconciling
that permutation or its parity. M3 shows why testing only for a
nonzero divisor is insufficient.

**R1–R2.** In `inc/CORE/poly/Poly.h` around lines 1527–1562, the
constant cases return a signed coefficient. The comment above
`res` specifies a power of the coefficient. A sign convention
alone cannot explain either magnitude.

**R3. Padded divisor.** Divide x² − 1 by x − 1, supplied as
ascending coefficients (−1, 1, 0, 0, 0). On ordinary unpadded
input the quotient has degree one and the remainder is zero.
With padding the quotient has degree −1 and the remainder still
has degree two. Both scale factors are one. The same padded pair
caused SIGSEGV in separate `gcd` and `res` calls. Their expected
results are a degree-one GCD and a zero resultant.

In `inc/CORE/poly/Poly.h:680–701`, `pseudoRemainder` contracts
a copy but tests the original divisor's storage degree. Here it
returns before the first reduction. The recursive GCD and resultant
can then repeat without reducing the true degree. Using
`tmpB.degree()` for the guard and the loop would also detect a
padded zero divisor before indexing its contracted coefficients.

**R4. Pseudo-division allocations.** On this build, one unpadded
division of x² − 1 by x − 1 leaked 144 bytes in eight allocations.
LeakSanitizer traced 24 direct bytes to the coefficient array at
`PolyBase.h:130` and eight direct bytes to `Poly.h:683`. The other
112 bytes were indirect leaks across six allocations.

The scale initialization at `Poly.h:683` dereferences a freshly
allocated one and loses the pointer. Assigning the value directly
would remove that allocation.
The trace also includes coefficient storage through `contract()`
and `reduceStep()`. When contraction sets the degree to −1,
the pointer overload of `set` in `PolyBase.h:115–134` skips
deleting the previous array. The destructor also skips deletion
at this degree. The reproducer returns normally from the call
with both polynomials on the stack.

**R5. Linear square-free part.** For x − 1 the mutated polynomial
has the expected degree one. The returned GCD has degree one too.
The contract at `Poly.h:1450–1467` describes the return value as
gcd(p, p′), which here is a unit. The early return for degree ≤ 1
returns the polynomial itself.

**R6. Signed overflow in resultants.** Use the two monomials of
degrees 46,341 and 46,342 in ascending degree order, in x for
`res` or in y for `resY`. The common root at zero implies a
zero resultant in each case. GCC's signed overflow sanitizer
stops in the argument swap at `Poly.h:1549` and `Curves.tcc:1466`
respectively. The degrees each fit in `int`, but their product
does not. For a parity check on nonnegative degrees, testing
whether both degrees are odd avoids the multiplication.

**R7. Missing powers in bivariate division.** Divide by y with
integer coefficients independent of x. The remainder should be
1 in every row. For this monic divisor the quotient is unique.

| Dividend | Expected quotient | Expected at y = 2 | Observed at y = 2 |
| --- | --- | --- | --- |
| y³ + y² + y + 1 | y² + y + 1 | 7 | 7 |
| y³ + 1 | y² | 4 | 1 |
| y³ + y + 1 | y² + 1 | 5 | 3 |
| 1 | 0 | 0 | 1 |

In `Curves.tcc:1152–1189`, `pseudoRemainderY` appends one
coefficient per reduction. Reversing this list loses skipped
powers. Placing each coefficient at the actual degree difference
would preserve gaps. When the dividend degree is smaller, the
early return gives the dividend instead of a zero quotient.

**R8. Assigning zero.** Construct the unit polynomial and
assign a default zero polynomial. The new degree is correctly −1
but LeakSanitizer reports a 16-byte leak on this build. The
control destroys the unit without assigning and is clean.
`PolyBase.h:101–110` sets the new degree before checking
whether to release the old coefficients. The destructor then
skips deletion. This case requires no pseudo-division.

**Leak checks on higher-level operations.** With
p = (x−1)(x−2)(x−3), the following independent processes returned
the expected observations. Each row uses one call. LeakSanitizer
reported the following totals after normal scope exit. These
are symptoms, and some traces share the sites in R4.

| Probe | Observation | Leaked bytes | Allocations |
| --- | --- | --- | --- |
| Evaluate p at 7 | 120 | 0 | 0 |
| GCD of p and (x−1)(x−2) | degree 2 | 192 | 10 |
| Sturm count for p | 3 | 256 | 18 |
| Eliminate y from y−x and y+x−1, evaluate at x = 7 | 13 | 808 | 45 |

**R9. Resultant signs and derivative magnitude.** The separate
[resultant probe](#resultant-probe) exercises the constant base case
from R1–R2 with an odd degree and follows it through `res` and `disc`.
The first three expectations come from evaluating the second
polynomial at the root of the first.

| Call | Expected | Observed |
| --- | ---: | ---: |
| `res(x−2, 3)` | 3 | −3 |
| `res(x−2, x−5)` | −3 | 3 |
| `res(x−2, x−2)` | 0 | 0 |
| `res(x³−2, 3x²)` | 108 | −18 |
| `disc(x³−2)` as a raw resultant | 108 | −18 |

The three complex roots of the monic cubic have product 2.
Multiplying the derivative values gives 3³ · 2² = 108.
In `inc/CORE/poly/Poly.h` around lines 1565–1576, `disc` documents
that it skips the discriminant sign and leading-coefficient correction.
Even under that convention, the magnitude should be 108. The
normalized discriminant is −108. The last two rows exercise the
same computation.

**F1. Integer bound conversion on LP64.** Constructing a
`BigFloat` from the signed long 4,294,967,297 gives 4,294,967,296.
The constructor explicitly defaults to `INT_PREC` (32 bits on
this machine) in `inc/CORE/BigFloat.h:70,100–105`. A singleton
Sturm query for the root of x − 4,294,967,297 consequently returns
zero roots. Converting through `BigInt` retains the integer and
the same query returns one. Would you consider a full-width default
for long inputs, or documenting the consequence for bounds?

**V1.** In the same linear algebra header, GCC finds two
`dotProduct` candidates at lines 91 and 364. The friend declaration
uses the enclosing scalar type for the return value. The free
template uses its own type parameter. This also breaks
`VectorT<CORE::Expr>::norm()` at line 304. The two compile-only
commands below isolate the calls.

**Z1.** `ComplexT<double>::arg()` in `inc/CORE/ComplexT.h:78–89`
loses the quadrant when it takes the arctangent of the ratio.
For −1−i it gives π/4 instead of 5π/4. For 1−i it gives 3π/4
instead of 7π/4. The polar conversion at lines 201–204 uses that
angle. Converting −1 to polar and back gives +1. Even subtracting
the positive real polar values 1 and 2 produces a real part of
+1. The subtraction at lines 287–294 goes through Cartesian form
and then converts the negative answer back. The checks below use
quadrant bounds and signs, so they tolerate ordinary rounding.

**Z2.** The polar equality overload for a scalar at
`inc/CORE/ComplexT.h:305–307` uses `mod` as a value. GCC reports
an invalid use of the member function when comparing
`PolarComplexT<double>(1.0)` with `1.0`. Use the
`CHECK_POLAR_EQUAL` command below to isolate the instantiation.

**Q1.** On the nonzero input −2/3, `BigRat::reciprocal()`
returns numerator 3 and denominator −2. Its `sgn()` reports +1.
The in-place destination form `b.inv(a)` returns −3/2 and reports
−1. In `inc/CORE/BigRat.h:217–222`, the reciprocal swaps the two
integers without restoring a positive denominator. Consider using
the same inversion as `inv` for nonzero values. The reproducer
reads the parts and sign before any further arithmetic.

**Q2.** Constructing a `BigRat` from `"6/8"` gives 3/4. Assignment
from the same text leaves 6/8. Assignment from
`std::string("6/-8")` leaves 6/−8 and the reported sign is
positive. The assignment overloads at `inc/CORE/BigRat.h:289–294`
call `set` without the canonicalization performed by the string
constructor in `inc/CORE/Gmpq.h`. Should both assignments restore
canonical form on valid input?

**A1.** In the default reference-counted build,
`inc/CORE/RefCounting.h:48–52` decrements the shared count before
allocating a copy. If that allocation throws, two live `BigRat`
objects still point at the same representation with count 1.
Destruction of either can leave the other dangling. This surfaced
in `ComplexT<BigRat>` addition with a refused allocation. The
separate probe below exercises just the scalar and exits before
destruction on failure. A possible fix is to allocate the copy
first, then decrement the original count and install the new
pointer. A retry should change only the requesting value.

**E1.** The four direct `acos` calls below did not finish
construction within two seconds apiece. The same executable
completed `acos(1/2)`. The branch at `inc/CORE/Expr.h:351–361`
recurses when |x| ≥ 1/√2. The new argument
√((1 + √(1 − x²))/2) is at least 1/√2 for every such x.
Consequently the reduction cannot reach the other branches
in exact arithmetic. Both endpoints map to 1/√2. Multiplying a
nonnegative angle by the sign of a negative argument cannot
produce the principal arccosine in [0, π].

One alternative for this branch is to compute
t = 2 asin(√((1 − |x|)/2)) and return t for x positive or π − t
for x negative. The asin argument is smaller than 1/2 throughout
the branch. Expected values for the four probes are approximately
0.6435011087932844, 2.498091544796509, π and zero, respectively.

**E2.** On the positive rational 1 + 10⁻⁴⁰⁰⁰, the logarithm is
strictly positive. The separate sign probe below obtained zero
with warnings in `Core_Diagnostics` from `inc/CORE/ExprRep.h:517–518`.
CORE reports that it hit the escape bound and conditions its
answer on the value being zero. Is there a supported way to
distinguish this result from a proved zero without reading a log?
This is a question about the sign interface at a refinement limit.

## Geometry

Intersection dimensions below use −1 for empty, 0 for a point,
1 for a line or nontrivial segment and 2 for a plane.

| ID | Expected | Observed and source |
| --- | --- | --- |
| L1 | Two coincident x-axes intersect in dimension 1 | −1. `ext/geom2d/line2d.cpp:100` checks parallelism first. |
| S1 | A closed singleton at x = 1 meets [0,3] in one point | Dimension 1 in both 2D and 3D. See `ext/geom2d/segment2d.cpp:120` and `ext/geom3d/segment3d.cpp:142`. |
| S2 | Opening a directed segment preserves its direction flag | Both flags become false. `setOpen` in `inc/CORE/geom2d/segment2d.h:89` writes the old open flag to the direction field. |
| P1 | The xy-plane coincides with itself, and meets the yz-plane in a line | The equal pair is disjoint and the transverse pair coincident. `ext/geom3d/plane3d.cpp:84–90,168–176` tests for a nonzero cross product and equal displacements. |
| P2 | First coefficient of (1,2,3,4) is 1 | `coeffients()[0]` returns 4. All four writes in `plane3d.cpp:72–81` target slot zero. |
| P3 | Distance to z = 0 is 1 for a parallel line or segment at z = 1, and 0 for one crossing the plane | Both overloads give 0 and 1 respectively. `plane3d.cpp:133–144` uses the intersection dimension as a Boolean. |
| P4 | Point (0,1,0) and the x-axis define a nontrivial plane | Both point-plus-line and point-plus-segment constructors produce trivial planes. `plane3d.cpp:49–59` constructs temporaries in the constructor bodies. |
| T1 | (2,0,0) lies beyond the finite edge of the unit right triangle | `contains` returns true. `ext/geom3d/triangle3d.cpp:39–57` accepts a zero orientation without checking the edge bounds. |
| T2 | Translating the triangle and exterior query (2,2,0) by (0,0,1) preserves exteriority | `inside` changes from false to true and `contains` returns true after translation. `triangle3d.cpp:39–77` uses the normal as a fixed viewpoint. Here the translated plane contains that viewpoint. |
| T3 | A distant coplanar segment and a triangle in a separate parallel plane both miss the unit triangle | Both `do_intersect` calls return true. `triangle3d.cpp:92–106,168–181` treats dimension −1 as true. |

## Contract questions

- **Q3**. The `Gmpq` constructor ignores the return from
  `mpq_set_str`. On this build `BigRat("bad")` silently produces
  0/1 while `set("bad")` returns −1. Is valid syntax a documented
  precondition? A checked constructor would distinguish malformed
  text from a genuine zero. The probe prints this observation
  separately from the failed checks.

- **L2**. With (0,0) → (1,0) and query (0,1), the free orientation
  returns +1 and the line member returns −1. Is the reversed sign
  intentional? See `inc/CORE/geom2d/line2d.h:82–83` and
  `ext/geom2d/line2d.cpp:65–73`.
- **G1**. `Polygon3d::verify()` rejects three noncollinear vertices.
  The warning says there are fewer than three. Should triangles
  be valid polygons? See `ext/geom3d/polygon3d.cpp:208–229`.
- **C1**. The three-point `Circle2d` constructor exits with status 1
  for collinear or repeated defining points, as seen in separate
  processes. Could the API offer a recoverable failure or document
  that callers must check orientation first? See
  `ext/geom2d/circle2d.cpp:25–32`.

## Ownership concerns from source review

These cases are excluded from the executable checks.

- **C2**. In `ext/geom2d/circle2d.cpp:35–74`, the default constructor
  leaves the two owning pointers unset, the destructor conditionally
  deletes them, and assignment copies the pointers. The center-based
  constructors also leave the orientation field unset. Please review
  initialization and copy ownership together.
- **T4**. The single-point case in
  `ext/geom3d/triangle3d.cpp:299–317` returns a point owned by a local
  polygon. Its destructor releases the nodes, whose destructors
  release the points. See `ext/geom3d/polygon3d.cpp:38–55` and
  `PointNode` in `inc/CORE/geom3d/polygon3d.h`. Please clarify
  ownership and ensure the result survives the return.

## Reproduction

Use the specified checkout with GMP and MPFR development files
installed. Save the C++ block below as `core.cpp` in a scratch
directory. Set `EXACTCORE_ROOT` to the checkout's `trunk` directory.
Build in Bash with these commands.

```bash
set -u
root=$(cd "$EXACTCORE_ROOT" && pwd)
flags=(-std=c++11 -O3 -DNDEBUG -DCORE_DEBUG -Dgnu -DCORE_LEVEL=3
       -Wno-deprecated-declarations -I"$root/inc" -I"$root/ext")
sources=("$root"/src/{MpfrIO,CoreDefs,CoreAux}.cpp
         "$root"/src/gmpxx/{isfuns,ismpz,ismpq,ismpf}.cc
         "$root"/ext/{linearAlgebra,geometry2d,geometry3d}.cpp)
g++ "${flags[@]}" core.cpp "${sources[@]}" -lmpfr -lgmp -o core-check
```

Run the following commands individually in the same shell.
The ordinary test returns 1 if any check fails. Run the two
constructor probes separately because the process exits inside
CORE. Run the angle and log probes in a scratch directory on Linux.
The angle loop uses GNU timeout and a 512 MiB address-space limit.
Exit 124 records a timeout. The timeout and log observations are
separate from the serial check count. Run each polynomial probe
separately too. The two padded recursive calls can crash on this
revision. The leak check uses GCC on Linux. The last three commands
should compile on a corrected build.

```bash
./core-check
./core-check flat
./core-check repeat point
./core-check acos 1/2
for x in 4/5 -4/5 -1 1; do
  (ulimit -v 524288; timeout -k 1 2 ./core-check acos "$x")
  echo "$x exit $?"
done
./core-check log-sign
./core-check division
./core-check padded
./core-check linear
./core-check quotient
./core-check integer-bound
(ulimit -c 0; ulimit -v 524288; timeout -k 1 3 ./core-check padded-gcd)
(ulimit -c 0; ulimit -v 524288; timeout -k 1 3 ./core-check padded-res)
g++ "${flags[@]}" -O1 -g -fsanitize=leak -fno-omit-frame-pointer core.cpp "${sources[@]}" -lmpfr -lgmp -o leak-check
./leak-check division
for probe in unit assign-zero eval-cubic gcd-cubic count-cubic eliminate-y; do
  ./leak-check "$probe"
done
g++ "${flags[@]}" -O1 -g -fsanitize=signed-integer-overflow -fno-sanitize-recover=signed-integer-overflow core.cpp "${sources[@]}" -lmpfr -lgmp -o degree-check
./degree-check res-degree
./degree-check resY-degree
g++ "${flags[@]}" -DCHECK_COPY core.cpp "${sources[@]}" -lmpfr -lgmp -o copy-check
./copy-check
g++ "${flags[@]}" -DCHECK_DOT -fsyntax-only core.cpp
g++ "${flags[@]}" -DCHECK_NORM -fsyntax-only core.cpp
g++ "${flags[@]}" -DCHECK_POLAR_EQUAL -fsyntax-only core.cpp
```

```cpp
#include <cmath>
#include <cstdlib>
#include <new>
#include <string>
#include <iostream>
#include <vector>
#include <CORE/CORE.h>
#include <CORE/ComplexT.h>
#include <CORE/geometry2d.h>
#include <CORE/geometry3d.h>
#include <CORE/linearAlgebraT.h>
#include <CORE/poly/Poly.h>
#include <CORE/poly/Curves.h>
#include <CORE/poly/Sturm.h>
#undef double
#undef long

#ifdef CHECK_COPY
static bool refuse = false;
void *operator new(std::size_t size) {
    if (refuse) {
        refuse = false;
        throw std::bad_alloc();
    }
    if (void *p = std::malloc(size ? size : 1)) return p;
    throw std::bad_alloc();
}
void operator delete(void *p) noexcept { std::free(p); }

int main() {
    CORE::BigRat a(3), b(a);
    if (a.get_rc() != 2) return 2;
    refuse = true;
    try {
        b += a;
        return 2;
    } catch (const std::bad_alloc&) {
        std::cout << "A1 owners " << a.get_rc() << " expected 2" << std::endl;
        if (a.get_rc() != 2 || b.get_rc() != 2) std::_Exit(1);
    }
    b += a;
    return a == 3 && b == 6 ? 0 : 1;
}
#else
static int failures = 0;

template<class T>
void check(const char* label, const T& actual, int expected) {
    const bool passed = actual == expected;
    failures += !passed;
    std::cout << (passed ? "PASS " : "FAIL ") << label
              << " got " << actual << " expected " << expected << '\n';
}

int main(int argc, char** argv) {
    using R = CORE::BigRat;
    using M = MatrixT<R>;
    using Z = CORE::BigInt;
    using P = CORE::Polynomial<Z>;
#ifdef CHECK_POLAR_EQUAL
    (void)(PolarComplexT<double>(1.0) == 1.0);
#endif
#ifdef CHECK_DOT
    VectorT<R> a(3), b(3);
    (void)dotProduct(a,b);
#endif
#ifdef CHECK_NORM
    VectorT<CORE::Expr> v(3);
    (void)v.norm();
#endif
    if (argc == 2) {
        const std::string key(argv[1]);
        if (key == "quotient") {
            const P one = P::Unity(), zero;
            auto divide = [&](const char* label, std::vector<P> f, int expected) {
                std::vector<P> y{zero, one};
                CORE::BiPoly<Z> a(f), b(y);
                const auto q = a.pseudoRemainderY(b);
                check(label, q.eval<Z>(Z(1),Z(2)), expected);
                check("R7 remainder", a.eval<Z>(Z(1),Z(2)), 1);
            };
            divide("R7 dense", {one,one,one,one}, 7);
            divide("R7 trailing", {one,zero,zero,one}, 4);
            divide("R7 internal", {one,one,zero,one}, 5);
            divide("R7 smaller", {one}, 0);
            return failures != 0;
        }
        if (key == "unit" || key == "assign-zero") {
            P a = P::Unity();
            if (key == "assign-zero") a = P();
            check("R8 degree", a.getTrueDegree(), key == "unit" ? 0 : -1);
            return failures != 0;
        }
        if (key == "eval-cubic" || key == "gcd-cubic" || key == "count-cubic") {
            const P p(std::vector<Z>{-6,11,-6,1});
            if (key == "eval-cubic") check("evaluation", p.eval(Z(7)), 120);
            if (key == "gcd-cubic") {
                const P q(std::vector<Z>{2,-3,1});
                check("GCD degree", CORE::gcd(p,q).getTrueDegree(), 2);
            }
            if (key == "count-cubic") check("count", CORE::Sturm<Z>(p).numberOfRoots(), 3);
            return failures != 0;
        }
        if (key == "eliminate-y") {
            const P slope(std::vector<Z>{1,0});
            std::vector<P> f{P(std::vector<Z>{0,-1}), slope};
            std::vector<P> g{P(std::vector<Z>{-1,1}), slope};
            CORE::BiPoly<Z> a(f), b(g);
            check("elimination", CORE::resY(a,b).eval(Z(7)), 13);
            return failures != 0;
        }
        if (key == "res-degree" || key == "resY-degree") {
            constexpr int m = 46341;
            if (key == "res-degree") {
                std::vector<Z> v(m + 2);
                v[m] = 1;
                P p(m, v.data());
                v[m] = 0;
                v[m + 1] = 1;
                P q(m + 1, v.data());
                std::cout << "R6 resultant " << CORE::res(p,q) << std::endl;
            } else {
                std::vector<P> v(m + 2);
                v[m] = P::Unity();
                CORE::BiPoly<Z> p(v);
                v[m] = P();
                v[m + 1] = P::Unity();
                CORE::BiPoly<Z> q(v);
                std::cout << "R6 degree " << CORE::resY(p,q).getTrueDegree() << std::endl;
            }
            return 0;
        }
        if (key == "integer-bound" && sizeof(long) >= 8) {
            const long n = static_cast<long>(4294967297LL);
            const CORE::BigFloat rounded(n), exact{Z(n)};
            Z coeff[] = {-n, 1};
            const CORE::Sturm<Z> roots(P(1, coeff));
            std::cout << "F1 long " << roots.numberOfRoots(rounded, rounded)
                      << " BigInt " << roots.numberOfRoots(exact, exact) << std::endl;
            return 0;
        }
        if (key == "integer-bound") return 2;
        if (key == "division" || key == "linear" || key == "padded" ||
            key == "padded-gcd" || key == "padded-res") {
            Z a[] = {-1, 0, 1}, b[] = {-1, 1, 0, 0, 0};
            P p(2, a), q(key.find("padded") == 0 ? 4 : 1, b);
            if (key == "padded-gcd") {
                std::cout << CORE::gcd(p,q).getTrueDegree() << std::endl;
            } else if (key == "padded-res") {
                std::cout << CORE::res(p,q) << std::endl;
            } else if (key == "linear") {
                const P g = q.sqFreePart();
                std::cout << "R5 GCD degree " << g.getTrueDegree()
                          << " remaining " << q.getTrueDegree() << std::endl;
            } else {
                Z scale;
                const P quotient = p.pseudoRemainder(q, scale);
                std::cout << "R3 quotient " << quotient.getTrueDegree()
                          << " remainder " << p.getTrueDegree()
                          << " scale " << scale << std::endl;
            }
            return 0;
        }
    }
    if (argc == 3 && std::string(argv[1]) == "acos") {
        const CORE::Expr x(R{argv[2]});
        std::cout << "E1 constructing acos " << argv[2] << std::endl;
        const auto angle = acos(x);
        std::cout << "E1 constructed" << std::endl;
        std::cout << angle.doubleValue() << std::endl;
        return 0;
    }
    if (argc == 2 && std::string(argv[1]) == "log-sign") {
        const std::string text = "1" + std::string(3999,'0') + "1/1"
                               + std::string(4000,'0');
        const CORE::Expr x(R{text});
        const int sign = CORE::sign(log(x));
        std::cout << "E2 sign " << sign << " expected 1" << std::endl;
        return 0;
    }
    const Point2d o(0,0), x(1,0), y(0,1);
    if (argc > 1) {
        Circle2d invalid(o, x, argc == 2 ? Point2d(2,0) : o);
        return 0;
    }

    const R minus("-2/3"), swapped = minus.reciprocal();
    check("Q1 denominator", swapped.denominator().get_si(), 2);
    check("Q1 sign", swapped.sgn(), -1);
    R inverse;
    inverse.inv(minus);
    check("Q1 inv control", inverse.sgn(), -1);
    R q("6/8");
    check("Q2 construction control", q.denominator().get_si(), 4);
    q = "6/8";
    check("Q2 assignment", q.denominator().get_si(), 4);
    q = std::string("6/-8");
    check("Q2 string denominator", q.denominator().get_si(), 4);
    check("Q2 string sign", q.sgn(), -1);
    const R malformed("bad");
    R checked;
    std::cout << "Q3 bad constructor " << malformed.numerator() << "/"
              << malformed.denominator() << " set " << checked.set("bad") << '\n';

    const double pi = std::acos(-1.0);
    const double third = ComplexT<double>(-1,-1).arg();
    const double fourth = ComplexT<double>(1,-1).arg();
    check("Z1 third quadrant", third > pi && third < 1.5*pi, 1);
    check("Z1 fourth quadrant", fourth > 1.5*pi && fourth < 2*pi, 1);
    const PolarComplexT<double> negative(ComplexT<double>(-1,0));
    check("Z1 negative real round trip", negative.re() < 0, 1);
    const PolarComplexT<double> one(1.), two(2.);
    check("Z1 polar subtraction", (one-two).re() < 0, 1);

    R entries[] = {0,0,-1, 0,1,0, 1,0,0};
    M a3(3,3,entries), b3(3);
    check("M1 determinant", a3.determinant(), 1);
    check("M1 augmented", a3.bareissInverse(&b3), 1);
    R swap[] = {0,1,0, 1,0,0, 0,0,1};
    M s(3,3,swap);
    check("M2 determinant", s.determinant(), -1);
    check("M2 augmented", s.bareissInverse(&b3), -1);
    R entries2[] = {0,1, 2,3};
    M a2(2,2,entries2), b2(2);
    const R scale = a2.bareissInverse(&b2);
    check("M3 augmented", scale, -2);
    check("M3 (A times block)[0,0] equals scale",
          (a2*b2)(0,0) == scale, 1);

    Z f[] = {-2,0,1}, c[] = {3}, g[] = {2,0,0,1}, h[] = {0,0,1};
    check("R1 constant", CORE::res(P(2,f),P(0,c)), 9);
    check("R2 repeated root", CORE::res(P(3,g),P(2,h)), 4);

    const Line2d axis(o,x), same(x,Point2d(3,0));
    check("L1 coincident lines", axis.intersects(same), 1);
    check("L2 free turn", orientation2d(o,x,y), 1);
    check("L2 line turn", axis.orientation(y), 1);
    Segment2d seg(o,Point2d(3,0)), point(x,x);
    check("S1 singleton 2D", seg.intersects(point), 0);
    seg.setDirected(true);
    seg.setOpen(true);
    check("S2 open", seg.isOpen(), 1);
    check("S2 directed", seg.isDirected(), 1);

    const Point3d O(0,0,0), X(1,0,0), Y(0,1,0), Z1(0,0,1);
    check("S1 singleton 3D", Segment3d(O,Point3d(3,0,0)).intersects(Segment3d(X,X)), 0);
    const Plane3d xy(O,X,Y), yz(O,Y,Z1);
    check("P1 equal", xy.isCoincident(xy), 1);
    check("P1 equal dimension", xy.intersects(xy), 2);
    check("P1 transverse", xy.isCoincident(yz), 0);
    check("P1 transverse dimension", xy.intersects(yz), 1);
    const auto coeff = Plane3d(1,2,3,4).coeffients();
    check("P2 first coefficient", coeff[0], 1);
    delete[] coeff;
    const Point3d high(1,0,1), low(0,0,-1);
    check("P3 parallel line", xy.distance(Line3d(Z1,high)), 1);
    check("P3 crossing line", xy.distance(Line3d(Z1,low)), 0);
    check("P3 parallel segment", xy.distance(Segment3d(Z1,high)), 1);
    check("P3 crossing segment", xy.distance(Segment3d(Z1,low)), 0);
    check("P4 point and line trivial", Plane3d(Y,Line3d(O,X)).isTrivial(), 0);
    check("P4 point and segment trivial", Plane3d(Y,Segment3d(O,X)).isTrivial(), 0);

    const Triangle3d t(O,X,Y), u(Z1,Point3d(1,0,1),Point3d(0,1,1));
    check("T1 edge extension", t.contains(Point3d(2,0,0)), 0);
    check("T2 before translation", t.inside(Point3d(2,2,0)), 0);
    check("T2 translated interior", u.inside(Point3d(2,2,1)), 0);
    check("T2 translated containment", u.contains(Point3d(2,2,1)), 0);
    check("T3 segment", t.do_intersect(Segment3d(Point3d(8,8,0),Point3d(9,8,0))), 0);
    check("T3 triangles", t.do_intersect(u), 0);
    Polygon3d polygon;
    polygon.addPoint(O);
    polygon.addPoint(X);
    polygon.addPoint(Y);
    const bool valid = polygon.verify();
    std::cout << '\n';
    check("G1 three vertices", valid, 1);
    std::cout << failures << " failed checks\n";
    return failures != 0;
}
#endif
```

## Resultant probe

Save this second program as `resultants.cpp`. Use the same Bash
arrays as in [Reproduction](#reproduction). The program returns 1
if any check fails. On the tested revision four checks fail and the
common-root control passes.

```bash
g++ "${flags[@]}" resultants.cpp "${sources[@]}" -lmpfr -lgmp -o resultants
./resultants
```

```cpp
#include <iostream>
#include <CORE/CORE.h>
#include <CORE/poly/Poly.h>
#undef double
#undef long

int main() {
    using Z = CORE::BigInt;
    using P = CORE::Polynomial<Z>;
    Z a[] = {-2,1}, b[] = {-5,1}, c[] = {3};
    Z f[] = {-2,0,0,1}, d[] = {0,0,3};
    int failures = 0;
    auto check = [&](const char* label, const Z& got, int expected) {
        std::cout << label << " got " << got << " expected " << expected << '\n';
        failures += got != expected;
    };
    check("constant", CORE::res(P(1,a), P(0,c)), 3);
    check("linear", CORE::res(P(1,a), P(1,b)), -3);
    check("common root", CORE::res(P(1,a), P(1,a)), 0);
    check("derivative", CORE::res(P(3,f), P(2,d)), 108);
    check("proxy", CORE::disc(P(3,f)), 108);
    return failures != 0;
}
```

## Bivariate storage

Eliminate one variable from p = y−x and q = 0. Both resultants
evaluate to zero, so no pseudo-division is needed. Encode q either
as a default zero or as two rows of two zeros. Each row below is
one process on x86-64 Linux with GCC 14.2.0 and LeakSanitizer.

| Call | Encoding of q | Value at 3 | Leaked bytes | Allocations |
| --- | --- | --- | --- | --- |
| resY | Default | 0 | 0 | 0 |
| resX | Default | 0 | 8 | 1 |
| resY | Padded | 0 | 112 | 6 |
| resX | Padded | 0 | 120 | 7 |

**R10. Transposing a nonzero operand.** In
`inc/CORE/poly/Curves.tcc:1266`, `BiPoly::convertXpoly` allocates
`xdegs` with one int per y row through the true degree. Only the
separate coefficient array is released. Here p has two rows.
Calling `convertXpoly` on p alone also leaks eight bytes. A local
`std::vector<int>` would release the degree table on scope exit.

**R11. Contracting a padded zero.** Even with resY alone, discovering
the true degree of q contracts both zero rows. The two coefficient
arrays account for 48 direct bytes and their contents for 64 indirect
bytes. In `inc/CORE/poly/Poly.h:425`, `contract()` calls the pointer
overload of `PolyBase::set` with degree −1. At `PolyBase.h:115–133`
the deletion is still inside the nonnegative-degree branch despite
the adjacent comment. The destructor skips the old storage. This is
a separate entry point from assignment in R8. Release the old array
also when setting degree −1 and leave the pointer null.

Save as `grids.cpp` and use the [build variables](#reproduction).

```cpp
#include <iostream>
#include <vector>
#include <CORE/CORE.h>
#include <CORE/poly/Curves.h>
#undef double
#undef long

int main(int argc, char** argv) {
  using Z = CORE::BigInt;
  using P = CORE::Polynomial<Z>;
  Z xs[] = {0,-1}, one[] = {1};
  std::vector<P> rows{P(1,xs), P(0,one)};
  CORE::BiPoly<Z> p(rows);
  Z zeros[] = {0,0};
  std::vector<P> blank{P(1,zeros), P(1,zeros)};
  CORE::BiPoly<Z> q = argc > 2 ? CORE::BiPoly<Z>(blank) : CORE::BiPoly<Z>();
  auto result = argc > 1 && argv[1][0] == 'x'
      ? CORE::resX(p,q) : CORE::resY(p,q);
  std::cout << result.eval(Z(3)) << std::endl;
}
```

```bash
g++ "${flags[@]}" -O1 -g -fno-omit-frame-pointer -fsanitize=leak -no-pie grids.cpp "${sources[@]}" -lmpfr -lgmp -o grids
export LSAN_OPTIONS=exitcode=23
for args in y x "y padded" "x padded"; do
  status=0
  ./grids $args || status=$?
  echo "$args $status"
done
```

The first process exits successfully. The other three print zero
before LeakSanitizer exits with status 23.

## Off-plane containment

**T5.** For the triangle with vertices (0,0,0), (6,0,0), (0,6,0),
every contained point must have z = 0. On 31 December 2026, with GCC
14.2.0 and the flags above, `isCoplanar` and `contains` returned the
following pairs.

| Query | Expected | Observed |
| --- | --- | --- |
| Interior control (1,1,0) | 1 1 | 1 1 |
| (1,1,2) | 0 0 | 0 1 |
| (1,1,−2) | 0 0 | 0 1 |
| Closed segment joining those two points | 0 0 | 0 1 |
| Triangle with vertices (1,1,2), (2,1,2), (1,2,2) | 0 0 | 0 1 |

The segment intersects the triangle at one interior point. Its endpoints
lie outside the plane. The other triangle lies entirely in z = 2.

`ext/geom3d/triangle3d.cpp:39–57` compares three orientation signs
without testing coplanarity. The segment and triangle overloads in
`inc/CORE/geom3d/triangle3d.h:88–96` call that point predicate on
each vertex. Please reject off-plane points before the orientation
test, or document any required caller check for all three overloads.
An independent finite-edge test is still needed for T1.

Save the next block as `containment.cpp`. Reuse the Bash arrays from
[Reproduction](#reproduction) in the same shell.

```bash
g++ "${flags[@]}" containment.cpp "${sources[@]}" -lmpfr -lgmp -o containment
./containment
```

```cpp
#include <iostream>
#include <CORE/CORE.h>
#include <CORE/geometry3d.h>

int main() {
    const Triangle3d t(Point3d(0,0,0), Point3d(6,0,0), Point3d(0,6,0));
    const Point3d on(1,1,0), off(1,1,2), below(1,1,-2);
    for (const auto& p : {on, off, below})
        std::cout << t.isCoplanar(p) << " " << t.contains(p) << "\n";
    const Segment3d segment(off, below);
    const Triangle3d lifted(off, Point3d(2,1,2), Point3d(1,2,2));
    std::cout << t.isCoplanar(segment) << " " << t.contains(segment) << "\n";
    std::cout << t.isCoplanar(lifted) << " " << t.contains(lifted) << "\n";
}
```

## Circle distance conventions

**C3.** Which distance should callers expect from each overload of
`Circle2d::distance`? The formulas in `inc/CORE/geom2d/circle2d.h:111–120`
subtract the radius or the sum of radii. In
`ext/geom2d/circle2d.cpp:103–117` the point overload preserves the sign.
The line and circle overloads clamp negative values to zero.

On 31 December 2026 the following probe used the same build settings
and revision. The first circle has center (0,0) and radius 5. Values
in each row follow the listed input order.

| Argument | Header formula | Observed |
| --- | --- | --- |
| Point (0,0) | −5 | −5 |
| Horizontal lines at y = 0, 5, 8 | −5, 0, 3 | 0, 0, 3 |
| Circles of radius 2 centered at x = 1, 4, 7, 10 on the x-axis | −6, −3, 0, 3 | 0, 0, 0, 3 |

The last two overloads give the gap to a closed disk or between
closed disks. A zero result cannot distinguish a secant from a tangent.
At x = 1 the smaller disk lies strictly inside the larger disk. The
boundaries are 5 − 1 − 2 = 2 units apart, yet the reported distance
is zero. Please document the clamping and the sets being measured,
or align the implementations with the signed formulas.

Save this block as `gaps.cpp` and reuse the Bash arrays from
[Reproduction](#reproduction).

```bash
g++ "${flags[@]}" gaps.cpp "${sources[@]}" -lmpfr -lgmp -o gaps
./gaps
```

```cpp
#include <iostream>
#include <CORE/CORE.h>
#include <CORE/geometry2d.h>

int main() {
    Circle2d a(Point2d(0,0), 5);
    std::cout << a.distance(Point2d(0,0)) << "\n";
    for (int y : {0, 5, 8}) {
        const Line2d line(Point2d(-10,y), Point2d(10,y));
        std::cout << a.distance(line) << "\n";
    }
    for (int x : {1, 4, 7, 10}) {
        Circle2d b(Point2d(x,0), 2);
        std::cout << a.distance(b) << "\n";
    }
}
```

## Singleton segments off the line

**S3.** Swapping two closed segments can turn a disjoint pair into a
reported positive-length overlap. On 31 December 2026 I tested the segment
A from (0,0) to (4,0) and the singleton P at (2,y) on the pinned revision.
The 3D test sets every z coordinate to zero. Each result column gives
the receiver first in the call to `intersects`.

| y | Expected dimension | 2D A,P | 2D P,A | 3D A,P | 3D P,A |
| --- | --- | --- | --- | --- | --- |
| 0 | 0 | 1 | 1 | 1 | 1 |
| 1 | −1 | 1 | −1 | −1 | 1 |
| 2 | −1 | 1 | −1 | −1 | −1 |
| 3 | −1 | −1 | −1 | −1 | −1 |

At y = 0 the intersection is one point, reproducing S1. At every
positive y the singleton lies off the supporting line. The y = 1
row shows the false hit in opposite operand orders in 2D and 3D.

Both segment overloads call `intersects(s.toLine())` before testing
collinear overlap. A singleton has no unique supporting line. Once
the collinear branch is reached, the dot product of the vectors from
the singleton to the two endpoints is y² − 4. This can be negative
or zero even for a point off the line. See
`ext/geom2d/segment2d.cpp:120–144` and
`ext/geom3d/segment3d.cpp:142–166`. Please handle closed singletons
before constructing either line. Two singletons need a point comparison.
For one singleton, test membership on the other segment and return
dimension 0 for a hit or −1 for a miss.

Save this probe as `singletons.cpp` and reuse the Bash arrays from
[Reproduction](#reproduction). The output columns follow the table,
omitting the expected dimension.

```cpp
#include <iostream>
#include <CORE/CORE.h>
#include <CORE/geometry2d.h>
#include <CORE/geometry3d.h>

int main() {
    const Segment2d a(Point2d(0,0), Point2d(4,0));
    const Segment3d b(Point3d(0,0,0), Point3d(4,0,0));
    for (int y : {0,1,2,3}) {
        const Point2d p(2,y);
        const Point3d q(2,y,0);
        const Segment2d s(p,p);
        const Segment3d t(q,q);
        std::cout << y << " " << a.intersects(s) << " " << s.intersects(a)
                  << " " << b.intersects(t) << " " << t.intersects(b) << "\n";
    }
}
```

```bash
g++ "${flags[@]}" singletons.cpp "${sources[@]}" -lmpfr -lgmp -o singletons
./singletons
```

## Rejected segment intersections

**S5.** On x86-64 Linux with GCC 14.2.0, each of the two
`Segment2d::intersection` overloads leaked a constructed point when
it rejected a crossing outside the horizontal segment. Take A from
(0,0) to (2,0) and B from (x,−1) to (x,1). Their supporting lines
meet at (x,0). Each row is a separate process. The caller releases
every non-null result.

| Second argument | x | Dimension | Object returned | Leaked bytes | Allocations |
| --- | --- | --- | --- | --- | --- |
| Line through B | 1 | 0 | Yes | 0 | 0 |
| Line through B | 3 | −1 | No | 8,520 | 147 |
| B | 1 | 0 | Yes | 0 | 0 |
| B | 3 | −1 | No | 5,200 | 77 |

The geometry is correct in all four cases. LeakSanitizer traces the
24 direct bytes in each miss to `ext/geom2d/line2d.cpp:125`. Both
callers in `ext/geom2d/segment2d.cpp` (lines 153 and 194) return null
after a failed membership check without freeing the point. The
remaining bytes are indirect. Keep the candidate in a local smart
pointer through the checks and release ownership only on acceptance.

Save as `miss.cpp` and use the [build variables](#reproduction).

```cpp
#include <iostream>
#include <memory>
#include <CORE/CORE.h>
#include <CORE/geometry2d.h>
#undef double
#undef long

int main(int argc, char** argv) {
  Segment2d a(Point2d(0,0), Point2d(2,0));
  int x = argc > 2 ? 3 : 1;
  Segment2d b(Point2d(x,-1), Point2d(x,1));
  Line2d line = b.toLine();
  std::unique_ptr<GeomObj> result;
  if (argc > 1 && argv[1][0] == 'l') {
    std::cout << a.intersects(line) << ' ';
    result.reset(a.intersection(line));
  } else {
    std::cout << a.intersects(b) << ' ';
    result.reset(a.intersection(b));
  }
  std::cout << (result != nullptr) << std::endl;
}
```

```bash
g++ "${flags[@]}" -O1 -g -fno-omit-frame-pointer -fsanitize=leak -no-pie miss.cpp "${sources[@]}" -lmpfr -lgmp -o miss
export LSAN_OPTIONS=exitcode=23
for kind in line segment; do
  for where in hit miss; do
    args=("$kind")
    if test "$where" = miss; then args+=(outside); fi
    status=0
    ./miss "${args[@]}" || status=$?
    echo "$kind $where $status"
  done
done
```

Both hits print `0 1` and exit successfully. Both misses print
`-1 0` before LeakSanitizer exits with status 23.

## Triangle intersections

On 31 December 2026, GCC 14.2.0 on x86-64 Linux produced the results
below on the same revision. Let `t` have vertices (0,0,0), (6,0,0),
(0,6,0). The first two output rows give x, then `do_intersect` and
`intersects` for a vertical line and for a segment of that line
from z = −1 to z = 1.

**T6.** Both cross the plane at (x,0,0). For x = 3 this point lies
on the closed edge. For x = 7 it lies beyond the endpoint.

| x | Expected row | Observed row |
| --- | --- | --- |
| 3 | `3 1 0 1 0` | `3 1 0 1 0` |
| 7 | `7 0 -1 0 -1` | `7 1 0 1 0` |

In `ext/geom3d/triangle3d.cpp:107–152` the transverse Boolean
tests accept any zero edge determinant before checking whether the
remaining signs conflict. The dimension queries use `intersection`
at lines 201–222, which passes the plane crossing to `contains`
(see T1). Please check both paths against the finite edge.

**T7.** Let `u` have vertices (1,1,0), (2,1,1), (2,1,−1).
Its intersection with z = 0 is the closed segment from (1,1,0) to
(2,1,0), entirely inside `t`. Every edge of `u` meets `t` at one
point. The third output row confirms the three dimensions, `0 0 0`.

The final row gives `u.do_intersect(t)`, `t.do_intersect(u)`,
`u.intersects(t)` and `t.intersects(u)`. Expected `1 1 1 1`, observed
`0 1 1 1`. The loop at `triangle3d.cpp:168–177` uses each dimension
as a Boolean. This is the false-negative counterpart of T3. Checking
for a nonnegative dimension would count a point and exclude an empty
intersection.

Save the next block as `contacts.cpp` and reuse the Bash arrays in
[Reproduction](#reproduction).

```bash
g++ "${flags[@]}" contacts.cpp "${sources[@]}" -lmpfr -lgmp -o contacts
./contacts
```

```cpp
#include <iostream>
#include <CORE/CORE.h>
#include <CORE/geometry3d.h>

int main() {
    const Triangle3d t(Point3d(0,0,0), Point3d(6,0,0), Point3d(0,6,0));
    for (int x : {3, 7}) {
        const Point3d a(x,0,-1), b(x,0,1);
        const Line3d l(a,b);
        const Segment3d s(a,b);
        std::cout << x << " " << t.do_intersect(l) << " " << t.intersects(l)
                  << " " << t.do_intersect(s) << " " << t.intersects(s) << "\n";
    }
    const Point3d a(1,1,0), b(2,1,1), c(2,1,-1);
    const Triangle3d u(a,b,c);
    std::cout << t.intersects(Segment3d(a,b)) << " "
              << t.intersects(Segment3d(a,c)) << " "
              << t.intersects(Segment3d(b,c)) << "\n";
    std::cout << u.do_intersect(t) << " " << t.do_intersect(u)
              << " " << u.intersects(t) << " " << t.intersects(u) << "\n";
}
```

## Coplanar triangle queries

**T8.** On 31 December 2026 with the same Linux build, three
`Triangle3d::do_intersect` calls terminated with SIGSEGV. Each call
ran in its own process. All twelve results repeated on three further
runs. The dimension queries returned the expected results in both
orders.

Let `t` be the triangle (0,0), (6,0), (0,6). All coordinates have
z = 0. The columns below give the four queries in order.

| Second triangle u | a · t.do_intersect(u) | b · u.do_intersect(t) | c · t.intersects(u) | d · u.intersects(t) |
| --- | --- | --- | --- | --- |
| m · edge midpoints | SIGSEGV | 1 | 2 | 2 |
| p · one shared vertex | SIGSEGV | SIGSEGV | 0 | 0 |
| e · reversed base | 1 | 1 | 1 | 1 |

Expected 1 for both Boolean queries in every row. The midpoint
triangle lies inside `t` and has area 9/2. The second pair meets
only at (6,0). The third shares the full base with interiors on
opposite sides. In the failing orders, the first edge of the receiver
meets the other triangle at a single point. See T4 and the edge loop
in `ext/geom3d/triangle3d.cpp:168–177`. The crash cause has not been
confirmed.

Save as `inscribed.cpp`. Use the Bash arrays in [Reproduction](#reproduction)
and GNU timeout. The three failed calls printed `exit 139`.

```cpp
#include <iostream>
#include <CORE/CORE.h>
#include <CORE/geometry3d.h>

int main(int argc, char** argv) {
    if (argc != 3) return 2;
    const Triangle3d t(Point3d(0,0,0), Point3d(6,0,0), Point3d(0,6,0));
    const Triangle3d m(Point3d(3,0,0), Point3d(3,3,0), Point3d(0,3,0));
    const Triangle3d p(Point3d(6,0,0), Point3d(7,0,0), Point3d(6,1,0));
    const Triangle3d e(Point3d(6,0,0), Point3d(0,0,0), Point3d(0,-6,0));
    const Triangle3d& u = *argv[1] == 'm' ? m : (*argv[1] == 'p' ? p : e);
    switch (*argv[2]) {
    case 'a': std::cout << t.do_intersect(u); break;
    case 'b': std::cout << u.do_intersect(t); break;
    case 'c': std::cout << t.intersects(u); break;
    case 'd': std::cout << u.intersects(t); break;
    default: return 2;
    }
    std::cout << std::endl;
}
```

```bash
g++ "${flags[@]}" inscribed.cpp "${sources[@]}" -lmpfr -lgmp -o inscribed
ulimit -c 0
for u in m p e;do
  for op in a b c d;do
    result=$(timeout 12 ./inscribed "$u" "$op") || result="exit $?"
    echo "$u $op $result"
  done
done
```

## Spatial reversal and plane intersections

On 1 January 2027 I ran the following cases directly against the pinned
revision. Let A = (0,0,0), B = (3,4,0) and C = (0,0,1).

**S4.** Reversing the segment AB changes it to BB, losing the endpoint
A. A second reversal still gives BB. In `ext/geom3d/segment3d.cpp:72–76`,
`reverse()` saves the original start in `p` but assigns the new start
to the stop. Assign the saved value to the stop. The first two output
lines test the endpoints after each reversal and check for collapse.

**P5.** The intersection of the XY plane and the closed segment BB
is the single point B. In `ext/geom3d/plane3d.cpp:156–166`,
`intersects(const Segment3d&)` returns 1 for every contained segment.
Check for equal endpoints in that branch and return 0 for the singleton.
The other three entries in the third row are controls for AB, AC and
a parallel segment at z = 1.

| Query | Expected | Observed |
| --- | --- | --- |
| Start B, stop A, collapsed | `1 1 0` | `1 0 1` |
| Start A, stop B after two reversals | `1 1` | `0 1` |
| Plane intersection dimensions | `0 1 0 -1` | `1 1 0 -1` |

**P6.** The entire line AB lies in the XY plane. The second invocation
prints the correct dimension 1. Instead of returning the common line
and printing a second 1, CORE reports `divide by zero` at
`inc/CORE/ExprRep.h:2112` and exits with status 1. In
`ext/geom3d/plane3d.cpp:181–192`, the point formula divides the zero
plane evaluation at A by the zero normal component of B − A. Return a
copy of the line for dimension 1 before applying the point formula.

Save this as `segments.cpp` and use the [build settings](#reproduction).
Run the contained-line query in a separate process.

```bash
g++ "${flags[@]}" segments.cpp "${sources[@]}" -lmpfr -lgmp -o segments
./segments
./segments contained
```

```cpp
#include <iostream>
#include <memory>
#include <CORE/CORE.h>
#include <CORE/geometry2d.h>
#include <CORE/geometry3d.h>
#undef double
#undef long

int main(int argc, char**) {
  Point3d a(0,0,0), b(3,4,0);
  Plane3d xy(a,Point3d(1,0,0),Point3d(0,1,0));
  if (argc > 1) {
    Line3d l(a,b);
    std::cout << xy.intersects(l) << std::endl;
    std::unique_ptr<GeomObj> hit(xy.intersection(l));
    std::cout << (dynamic_cast<Line3d*>(hit.get()) != nullptr) << std::endl;
    return 0;
  }
  Segment3d s(a,b);
  s.reverse();
  std::cout << (s.startPt()==b) << ' ' << (s.stopPt()==a) << ' '
            << (s.startPt()==s.stopPt()) << '\n';
  s.reverse();
  std::cout << (s.startPt()==a) << ' ' << (s.stopPt()==b) << '\n';
  Point3d c(0,0,1);
  std::cout << xy.intersects(Segment3d(b,b)) << ' '
            << xy.intersects(Segment3d(a,b)) << ' '
            << xy.intersects(Segment3d(a,c)) << ' '
            << xy.intersects(Segment3d(c,Point3d(1,0,1))) << '\n';
}
```

## Parallel and coplanar triangle cuts

On 1 January 2027 I tested the same triangle as in T6, with vertices
A = (0,0,0), B = (6,0,0) and C = (0,6,0). The table columns show
`Triangle3d::do_intersect` for the entire line DE and the closed
segment DE. Both overloads return Booleans.

**T9.** Take D = (1,1,1) and E = D + (dx,dy,0). The line stays at
z = 1 while the triangle lies at z = 0. The plane query correctly
reports dimension −1 in every row. The line query reports a hit for
each direction parallel to a triangle edge.

| (dx,dy) | Expected line, segment | Observed line, segment |
| --- | --- | --- |
| (0,1) | `0 0` | `1 0` |
| (1,−1) | `0 0` | `1 0` |
| (1,0) | `0 0` | `1 0` |
| (1,1) | `0 0` | `0 0` |

In `ext/geom3d/triangle3d.cpp:127–153`, a zero orientation suffices
to accept the line. Parallel supporting lines are coplanar even when
they have no common point. Please reject lines parallel to and outside
the triangle plane before testing the edges. For transverse probes,
T6 still requires a finite edge test.

**T10.** Now take D = (−1,y,0) and E = (5,y+6,0). Writing k = y+1,
the line meets the triangle exactly where max(0,−k) ≤ x ≤ (6−k)/2.
For these rows the segment covers every such point. At y = −1 the
intersection runs from A to (3,3,0), yet both overloads return false.
At y = 7 both return true for an empty intersection.

| y | Line dimensions against AB, BC, AC | Expected line, segment | Observed line, segment |
| --- | --- | --- | --- |
| −2 | `0 0 -1` | `1 1` | `1 1` |
| −1 | `0 0 0` | `1 1` | `0 0` |
| 0 | `-1 0 0` | `1 1` | `1 1` |
| 7 | `-1 -1 -1` | `0 0` | `1 1` |

The coplanar branches at `triangle3d.cpp:92–106,127–137` convert edge
dimensions directly to Booleans. Compare each dimension with zero
using `>= 0` so a point counts and a disjoint edge does not. The two
positive controls currently succeed because each misses one edge.

Save the block as `cuts.cpp` and use the [build settings](#reproduction).
The first four lines print dx, dy, plane dimension and both Booleans.
The last four print y, the three edge dimensions and both Booleans.

```bash
g++ "${flags[@]}" cuts.cpp "${sources[@]}" -lmpfr -lgmp -o cuts
./cuts
```

```cpp
#include <iostream>
#include <CORE/CORE.h>
#include <CORE/geometry3d.h>

int main() {
  Point3d a(0,0,0), b(6,0,0), c(0,6,0);
  Triangle3d t(a,b,c);
  for (int dx : {0,1}) {
    for (int dy : {-1,0,1}) {
      if (!dx && dy <= 0) continue;
      Point3d d(1,1,1), e(1+dx,1+dy,1);
      Line3d l(d,e);
      std::cout << dx << " " << dy << " " << t.toPlane().intersects(l)
                << " " << t.do_intersect(l) << " "
                << t.do_intersect(Segment3d(d,e)) << "\n";
    }
  }
  for (int y : {-2,-1,0,7}) {
    Point3d d(-1,y,0), e(5,y+6,0);
    Line3d l(d,e);
    Segment3d s(d,e);
    std::cout << y << " " << Segment3d(a,b).intersects(l)
              << " " << Segment3d(b,c).intersects(l)
              << " " << Segment3d(a,c).intersects(l)
              << " " << t.do_intersect(l) << " " << t.do_intersect(s) << "\n";
  }
}
```

## Student sphere planner

On 31 December 2026, I tested the classifier in
[`progs/students/xinwei/3d-ball/Draw.cpp`](https://github.com/NYU-Courant-Institute/exactCorelib/blob/e9b4e4af404e657d74741d0e1e6fb18ab19e0838/trunk/progs/students/xinwei/3d-ball/Draw.cpp#L680-L715).
This example uses its own floating-point geometry. The probe calls the
original distance and box routines without starting the graphics interface.
GCC 14.2.0 on x86-64 Linux gave the same results at `-O0`, `-O2` and `-O3`.

Each box contains sphere centers in `[-1,1]^3` with one obstacle face.
Line 111 defines mixed as 0, stuck as 1 and free as −1. The distance
column gives the observed squared distance from the box center.

| Case | Sphere radius | Distance squared | Expected type | Observed type |
| --- | ---: | ---: | ---: | ---: |
| outer | 1 | 6.020833 | 0 | -1 |
| inner | 3 | 2.083333 | 0 | 1 |
| flat | 1 | NaN | 0 | -1 |
| far | 1 | 64 | -1 | -1 |
| near | 3 | 0 | 1 | 1 |

**X1. A cube can be labeled entirely free or entirely stuck despite
containing both kinds of positions.** Lines 684–685 use the planar
corner distance `sqrt(2) * radius`. The maximum displacement in a cube
is `sqrt(3) * radius` for the stored half-width.

The first two triangles have cyclically permuted vertices. For a plane
`x+y+z=s`, the projection of any diagonal point `(t,t,t)` is their
centroid. The squared distance is `(s-3t)^2/3`.

- For outer, `s=17/4`. The center is free at `289/48 > 1`, while
  `(1,1,1)` collides at `25/48 < 1`.
- For inner, `s=5/2`. The center collides at `25/12 < 9`, while
  `(-1,-1,-1)` is free at `121/12 > 9`.

**X2. A collapsed triangle can be classified free even across its
segment.** For flat, the face spans the x-axis from −10 to 20. The
origin lies on it and `(1,1,1)` has squared distance 2. The Gram
determinant at line 491 vanishes. Lines 565–568 multiply zero by an
infinite reciprocal. Neither comparison at lines 708–709 accepts the
resulting NaN. Handle zero-area faces as closed segments or points,
or reject them explicitly before classification. A nonfinite distance
should never establish clearance.

The controls place the triangle in `z=8` or through the origin.
For near, even the farthest cube corner is within distance `sqrt(3)`
of the origin.

Save this as `planner.cpp` in `trunk`. The shell commands extract the
unchanged declarations and functions at the pinned revision.

```cpp
#include <math.h>
#include <stdio.h>
#include "planner.inc"

void probe(const char *label, int radius, Coord a, Coord b, Coord c) {
    sphereRadius = radius;
    faces[0].coord[0] = a;
    faces[0].coord[1] = b;
    faces[0].coord[2] = c;
    float d2 = getDistToFace(0, 0, 0, 0);
    printf("%s %.8g %d\n", label, d2, getBoxType(0));
}

int main() {
    obstacleCounter = 1;
    boxes[0].x = boxes[0].y = boxes[0].z = 0;
    boxes[0].radius = 1;
    probe("outer", 1, {4,-1,1.25}, {1.25,4,-1}, {-1,1.25,4});
    probe("inner", 3, {3,-1,.5}, {.5,3,-1}, {-1,.5,3});
    probe("flat",  1, {-10,0,0}, {10,0,0}, {20,0,0});
    probe("far",   1, {-1,-1,8}, {1,-1,8}, {0,1,8});
    probe("near",  3, {-1,-1,0}, {1,-1,0}, {0,1,0});
}
```

```bash
sed -n '25p;37p;90,126p;408,715p' progs/students/xinwei/3d-ball/Draw.cpp > planner.inc
g++ -std=c++17 -O2 planner.cpp -o planner
./planner
```
