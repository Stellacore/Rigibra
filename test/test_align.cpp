//
// MIT License
//
// Copyright (c) 2025 Stellacore Corporation
//
// Permission is hereby granted, free of charge, to any person obtaining a copy
// of this software and associated documentation files (the "Software"), to deal
// in the Software without restriction, including without limitation the rights
// to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
// copies of the Software, and to permit persons to whom the Software is
// furnished to do so, subject to the following conditions:
//
// The above copyright notice and this permission notice shall be included in
// all copies or substantial portions of the Software.
//
// THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
// IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
// FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
// AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
// LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
// OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
// SOFTWARE.
//


/*! \file
\brief Unit tests (and example) code for Rigibra::NS::CN
*/


#include "align.hpp"

#include <Engabra>
#include <Rigibra>

#include <array>
#include <iostream>
#include <limits>
#include <sstream>
#include <vector>


namespace test
{
	inline
	bool
	nearlySameAttitude
		( rigibra::Attitude const & att1wR
		, rigibra::Attitude const & att2wR
		, double const & tol
		)
	{
		bool same{ false };
		using namespace rigibra;
		using namespace engabra;
		double const maxErr
			{ std::max<double>
				({ g3::magnitude(att1wR(g3::e1) - att2wR(g3::e1))
				 , g3::magnitude(att1wR(g3::e2) - att2wR(g3::e2))
				 , g3::magnitude(att1wR(g3::e3) - att2wR(g3::e3))
				})
			};
		same = (maxErr < tol);
		/*
		using engabra::g3::io::enote;
		std::cout << "maxErr: " << enote(maxErr) << '\n';
		std::cout << "   tol: " << enote(tol) << '\n';
		std::cout << "  same: " << same << '\n';
		*/
		return same;
	}

} // [test]


namespace
{
	//! Check spinor square root computed from a mid direction
	void
	testSpinRoot
		( std::ostream & oss
		)
	{
		using namespace engabra;

		g3::Vector const xVec{ 2., 4., -3. };
		g3::Vector const nVec{ -4., 3., 5. };
	//	g3::Vector const xVec{ 1., 0., 0. };
	//	g3::Vector const nVec{ 1., 1., 0. };

		g3::Vector const xDir{ g3::direction(xVec) };
		g3::Vector const nDir{ g3::direction(nVec) };
		g3::Vector const mDir{ g3::direction(xDir + nDir) };

		// Check the basic math relationships

		g3::Spinor const spinR1{ nDir * xDir };
		g3::Spinor const spinQ1{ mDir * xDir }; // rotate x into n
		g3::Spinor const spinQ2{ spinQ1 * spinQ1 };

		double const tol{ 2. * std::numeric_limits<double>::epsilon() };

		g3::Vector const gotQ1x{ (spinQ1 * xDir * reverse(spinQ1)).theVec };
		g3::Vector const & expQ1x = nDir;
		if (! g3::nearlyEquals(gotQ1x, expQ1x, tol))
		{
			oss << "Failure of x to n rotation test\n";
			oss << "exp: " << expQ1x << '\n';
			oss << "got: " << gotQ1x << '\n';
		}

		if (! g3::nearlyEquals(spinQ2, spinR1, tol))
		{
			oss << "Failure of half-spinor (square root) test\n";
			oss << "spinQ1: " << spinQ1 << '\n';
			oss << "spinQ2: " << spinQ2 << '\n';
			oss << "spinR1: " << spinR1 << '\n';
		}

		// Check rigibra::align functions

		g3::Spinor const & expSpinQ1 = spinQ1;
		g3::Spinor const gotSpinQ1
			{ rigibra::align::spinorShortPathFromInto(xDir, nDir) };
		if (! g3::nearlyEquals(gotSpinQ1, expSpinQ1, tol))
		{
			oss << "Failure of align::spinorShortPathFromInto test\n";
			oss << "exp: " << expSpinQ1 << '\n';
			oss << "got: " << gotSpinQ1 << '\n';
		}

		// check singular case of one half turn
		g3::Vector const expIntoX{ -xVec }; // check normalization
		g3::Spinor const gotSpinHalf
			{ rigibra::align::spinorShortPathFromInto(xDir, expIntoX) };
		g3::Vector const gotIntoX
			{ (gotSpinHalf * xVec * reverse(gotSpinHalf)).theVec };
		if (! g3::nearlyEquals(gotIntoX, expIntoX, tol))
		{
			oss << "Failure of align::spinorShortPathFromInto test\n";
			oss << "exp: " << expIntoX << '\n';
			oss << "got: " << gotIntoX << '\n';
			oss << "gotSpinHalf: " << gotSpinHalf << '\n';
		}
	}

	//! Test singular cases - half turn primary rotation
	void
	testSingularAlign1
		( std::ostream & oss
		)
	{
		using namespace engabra;

		// exact pair is half turn different
		g3::Vector const expFromVecA{  g3::e1 };          // x
		g3::Vector const expIntoVecA{ -g3::e1 };          // a

		g3::Vector const expFromVecB{  g3::e2 };          // y
		g3::Vector const expIntoVecB{ -g3::e2 + g3::e1 }; // b

		// result should align vectors 'A' exactly
		using namespace rigibra;
		align::ExactPair<g3::Vector> const exact
			( align::From<g3::Vector>{ expFromVecA }
			, align::Into<g3::Vector>{ expIntoVecA }
			);
		// result should align vectors 'B' as close as possible
		// (e.g. alignment of the rejection of vecB from vecA)
		align::ClosePair<g3::Vector> const close
			( align::From<g3::Vector>{ expFromVecB }
			, align::Into<g3::Vector>{ expIntoVecB }
			);

		Attitude const expIntoWrtFrom
			{ PhysAngle{ g3::turnHalf * g3::e12 } };
		Attitude const gotIntoWrtFrom
			{ rigibra::align::attitudeBetween(exact, close) };

		constexpr double tol{ 4. * std::numeric_limits<double>::epsilon() };
		if (! test::nearlySameAttitude(gotIntoWrtFrom, expIntoWrtFrom, tol))
		{
			oss << "Failure of Attitude transform value test1\n";
			oss << "exp: " << expIntoWrtFrom << '\n';
			oss << "got: " << gotIntoWrtFrom << '\n';
		}
	}

	//! Test singular cases - half turn secondary rotation
	void
	testSingularAlign2
		( std::ostream & oss
		)
	{
		using namespace engabra;
		using namespace rigibra;

		g3::Vector const expFromVecA{ -3., 2., -5. };
		g3::Vector const expIntoVecA{ expFromVecA };

		g3::BiVector const planeDirP{ g3::e123 * g3::direction(expFromVecA) };
		Attitude const expIntoWrtFrom{ PhysAngle{ g3::turnHalf * planeDirP } };

		// close pair is half turn different
		g3::Vector const expFromVecB{ (1./16.)*g3::Vector{ 17., -19., 13. } };
		g3::Vector const expIntoVecB{ expIntoWrtFrom(expFromVecB) };

		// result should align vectors 'A' exactly
		align::ExactPair<g3::Vector> const exact
			( align::From<g3::Vector>{ expFromVecA }
			, align::Into<g3::Vector>{ expIntoVecA }
			);
		// result should align vectors 'B' as close as possible
		// (e.g. alignment of the rejection of vecB from vecA)
		align::ClosePair<g3::Vector> const close
			( align::From<g3::Vector>{ expFromVecB }
			, align::Into<g3::Vector>{ expIntoVecB }
			);

		Attitude const gotIntoWrtFrom
			{ rigibra::align::attitudeBetween(exact, close) };

		constexpr double tol{ 4. * std::numeric_limits<double>::epsilon() };
		if (! test::nearlySameAttitude(gotIntoWrtFrom, expIntoWrtFrom, tol))
		{
			oss << "Failure of Attitude transform value test2\n";
			oss << "exp: " << expIntoWrtFrom << '\n';
			oss << "got: " << gotIntoWrtFrom << '\n';
		}
	}


	//! Examples for documentation
	void
	testExampleCase
		( std::ostream & oss
		)
	{
		// [DoxyExample01]

		// two frames that are arbitrarily aligned with respect to each other.
		rigibra::Attitude const expIntoWrtFrom
			{ rigibra::PhysAngle{ engabra::g3::BiVector{ -.2, .4, -.5 } } };

		// specify the post conditions that are desired to be satisfied
		// by the computed transformation
		using engabra::g3::Vector;
		// Exact relationship (pair of vector satisfies rotation)
		Vector const expFromVecA{ 1., 0., 0. };
		Vector const expIntoVecA{ expIntoWrtFrom(expFromVecA) };
		// Close relationship (pair of projection satisfies rotation)
		Vector const expFromVecB{ 0., 1., 0. };
		Vector const expIntoVecB{ expIntoWrtFrom(expFromVecB) };

		// result should align vectors 'A' exactly
		rigibra::align::ExactPair<Vector> const exact
			( rigibra::align::From<Vector>{ expFromVecA }
			, rigibra::align::Into<Vector>{ expIntoVecA }
			);
		// result should align vectors 'B' as close as possible
		// (e.g. alignment of the rejection of vecB from vecA)
		rigibra::align::ClosePair<Vector> const close
			( rigibra::align::From<Vector>{ expFromVecB }
			, rigibra::align::Into<Vector>{ expIntoVecB }
			);

		// compute attitude transformation associated with specified conditions
		rigibra::Attitude const gotIntoWrtFrom
			{ rigibra::align::attitudeBetween(exact, close) };

		// Vector 'A' will transform exactly I.e.
		// Expect: gotIntoVecA == expIntoVecA (from above)
		Vector const gotIntoVecA{ gotIntoWrtFrom(expFromVecA) };
		// Vector 'B' will transform a closely as possible, but generally
		// not exactly. For Vec/Vec alignment, this means the *rejection*
		// of B from A will transform exactly. I.e.
		// Expect: gotIntoDiffAB == expIntoDiffAB
		Vector const expIntoDiffAB{ expIntoVecB - expIntoVecA };
		Vector const expFromDiffAB{ expFromVecB - expFromVecA };
		Vector const gotIntoDiffAB{ gotIntoWrtFrom(expFromDiffAB) };

		// [DoxyExample01]

		constexpr double tol{ 4. * std::numeric_limits<double>::epsilon() };

		if (! engabra::g3::nearlyEquals(gotIntoVecA, expIntoVecA, tol))
		{
			oss << "Failure of vecA transform alignment\n";
			oss << "exp: " << expIntoVecA << '\n';
			oss << "got: " << gotIntoVecA << '\n';
		}

		if (! engabra::g3::nearlyEquals(gotIntoDiffAB, expIntoDiffAB, tol))
		{
			oss << "Failure of DiffAB transform alignment\n";
			oss << "exp: " << expIntoDiffAB << '\n';
			oss << "got: " << gotIntoDiffAB << '\n';
		}

		if (! test::nearlySameAttitude(gotIntoWrtFrom, expIntoWrtFrom, tol))
		{
			oss << "Failure of Attitude transform value test\n";
			oss << "exp: " << expIntoWrtFrom << '\n';
			oss << "got: " << gotIntoWrtFrom << '\n';
		}
	}

	//! Check attitudeBetween() for dual entities
	void
	testDualFunctions
		( std::ostream & oss
		)
	{
		using namespace engabra;
		using namespace rigibra::align;

		// generate a pseudo-random alignments
		rigibra::Attitude const expAtt
			(rigibra::PhysAngle{ g3::BiVector{ -.4, .3, -2. } });

		g3::Vector const xVec{  1.,  0.,  0. };
		g3::Vector const aVec{  expAtt(xVec) };

		g3::Vector const yVec{  1.,  .5,  0. };
		g3::Vector const bVec{  expAtt(yVec + g3::e2) };

		// generate a pseudo-random directions - initially as vectors
		ExactPair<g3::Vector> const exactVecPair
			{ From<g3::Vector>{ xVec }
			, Into<g3::Vector>{ aVec }
			};
		ClosePair<g3::Vector> const closeVecPair
			{ From<g3::Vector>{ yVec }
			, Into<g3::Vector>{ bVec }
			};

		// use dual transforms to convert between representations
		ExactPair<g3::BiVector> const exactBivPair
			( From<g3::BiVector>{ g3::dual(exactVecPair.fromDir()) }
			, Into<g3::BiVector>{ g3::dual(exactVecPair.intoDir()) }
			);
		ClosePair<g3::BiVector> const closeBivPair
			( From<g3::BiVector>{ g3::dual(closeVecPair.fromDir()) }
			, Into<g3::BiVector>{ g3::dual(closeVecPair.intoDir()) }
			);

		/*
		std::cout << '\n';
		std::cout << "exactFrom: " << exactVecPair.fromDir() << '\n';
		std::cout << "exactInto: " << exactVecPair.intoDir() << '\n';
		std::cout << "  attInto: " << expAtt(exactVecPair.fromDir()) << '\n';
		std::cout << "closeFrom: " << closeVecPair.fromDir() << '\n';
		std::cout << "closeInto: " << closeVecPair.intoDir() << '\n';
		std::cout << "  attInto: " << expAtt(closeVecPair.fromDir()) << '\n';
		*/

		// get alignment attitude for each representation
		rigibra::Attitude const gotAttVecVec
			{ attitudeBetween(exactVecPair, closeVecPair) };
		rigibra::Attitude const gotAttBivVec
			{ attitudeBetween(exactBivPair, closeVecPair) };
		rigibra::Attitude const gotAttVecBiv
			{ attitudeBetween(exactVecPair, closeBivPair) };
		rigibra::Attitude const gotAttBivBiv
			{ attitudeBetween(exactBivPair, closeBivPair) };

		// compare each alignment result with original
		constexpr double tol{ 4. * std::numeric_limits<double>::epsilon() };

		if (! test::nearlySameAttitude(gotAttVecVec, expAtt, tol))
		{
			oss << "Failure of Dual VecVec test\n";
			oss << "exp: " << expAtt << '\n';
			oss << "got: " << gotAttVecVec << '\n';
		}

		if (! test::nearlySameAttitude(gotAttBivVec, expAtt, tol))
		{
			oss << "Failure of Dual BivVec test\n";
			oss << "exp: " << expAtt << '\n';
			oss << "got: " << gotAttBivVec << '\n';
		}

		if (! test::nearlySameAttitude(gotAttVecBiv, expAtt, tol))
		{
			oss << "Failure of Dual VecBiv test\n";
			oss << "exp: " << expAtt << '\n';
			oss << "got: " << gotAttVecBiv << '\n';
		}

		if (! test::nearlySameAttitude(gotAttBivBiv, expAtt, tol))
		{
			oss << "Failure of Dual BivBiv test\n";
			oss << "exp: " << expAtt << '\n';
			oss << "got: " << gotAttBivBiv << '\n';
		}
	}

	//! Check transformBetween()
	void
	testTransform
		( std::ostream & oss
		)
	{
		using namespace engabra;
		using namespace rigibra;

		// generate a pseudo-random alignments
		Location const expLoc{ 23., -7., 11 };
		Attitude const expAtt(PhysAngle{ g3::BiVector{ .4, -.7, .5 } });
		Transform const expXform{ expLoc, expAtt };

		std::array<g3::Vector, 3u> const fromPnts
			{ g3::Vector{ 7., 2., -4. }
			, g3::Vector{ -5., 2., 7. }
			, g3::Vector{ 6., 2., -4. }
			};
		std::vector<g3::Vector> const intoPnts
			{ expXform(fromPnts[0])
			, expXform(fromPnts[1])
			, expXform(fromPnts[2])
			};

		Transform const gotXform
			{ align::transformBetweenFromInto(fromPnts, intoPnts) };

		constexpr double tol{ 16. * std::numeric_limits<double>::epsilon() };

		Attitude const & gotAtt = gotXform.theAtt;
		if (! test::nearlySameAttitude(gotAtt, expAtt, tol))
		{
			oss << "Failure of transform attitude test\n";
			oss << "exp: " << expAtt << '\n';
			oss << "got: " << gotAtt << '\n';
		}
		g3::Vector const & gotLoc = gotXform.theLoc;
		if (! g3::nearlyEquals(gotLoc, expLoc, tol))
		{
			g3::Vector const difLoc{ gotLoc - expLoc };
			oss << "Failure of transform location test\n";
			oss << "exp: " << expLoc << '\n';
			oss << "got: " << gotLoc << '\n';
			oss << "dif: " << difLoc << '\n';
		}
	}

}

//! Check behavior of NS
int
main
	()
{
	int status{ 1 };
	std::stringstream oss;

	testSpinRoot(oss);
	testSingularAlign1(oss);
	testSingularAlign2(oss);
	testExampleCase(oss);
	testDualFunctions(oss);
	testTransform(oss);

	if (oss.str().empty()) // Only pass if no errors were encountered
	{
		status = 0;
	}
	else
	{
		// else report error messages
		std::cerr << "### FAILURE in test file: " << __FILE__ << std::endl;
		std::cerr << oss.str();
	}
	return status;
}

