//
// MIT License
//
// Copyright (c) 2024 Stellacore Corporation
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


#ifndef Rigibra_type_INCL_
#define Rigibra_type_INCL_

/*! \file
\brief Contains fundamental types for expressing rigid body orientations.

Example:
\snippet test_type.cpp DoxyExample01

*/

#include <Engabra>

#include <limits>


namespace rigibra
{

	using Location = engabra::g3::Vector;

	/*! \brief Physically meaningful 3D angle (size and plane of rotation).
	 *
	 * This class exists to provide type safety and mitigate confusion
	 * working with different angle interpreations. A primary use of
	 * this class is providing type-safe interaction with Attitude
	 * instances.
	 *
	 * Notably this class provides a distinction from SpinAngle.
	 * This PhysAngle type is generally most useful at the application
	 * level and for data i/o, compared with the SpinAngle class that
	 * is most useful in mathematical contexts. The PhysAngle has the
	 * same direction, but twice the magnitude as corresponding SpinAngle.
	 *
	 * Interpretation
	 * \snippet test_type.cpp DoxyExampleAngle
	 *
	 */
	struct PhysAngle
	{
		//! Size and direction of physical rotation angle (default to null).
		engabra::g3::BiVector theBiv
			{engabra::g3::null<engabra::g3::BiVector>()};

		//! PhysAngle with magnitude in closed range [0,pi].
		inline
		static
		PhysAngle
		principal
			( PhysAngle const & inAngle
			)
		{
			using namespace engabra;
			g3::BiVector const & inBiv = inAngle.theBiv;
			g3::BiVector outBiv{ inBiv };
			double const inMag{ g3::magnitude(inBiv) };
			if (g3::pi < inMag)
			{
				g3::BiVector const inDir{ g3::direction(inBiv) };
				// outMag = std::atan2(std::sin(outMag), std::cos(outMag));
				double outMag{ inMag };
				while (g3::pi < outMag)
				{
					outMag -= g3::turnFull;
				}
				outBiv = outMag * inDir;
			}

			return PhysAngle{ outBiv };
		}

	}; // PhysAngle

	/*! \brief Mathematically convenient 3D angle (size and plane of rotation).
	 *
	 * This class exists to provide type safety and mitigate confusion
	 * working with different angle interpreations. A primary use of
	 * this class is providing type-safe interaction with Attitude
	 * instances.
	 *
	 * Notably this class provides a distinction from PhysAngle.
	 * This SpinAngle type is generally most useful for mathematical
	 * contexts and internal implementations. The Spinangle has the
	 * same direction but have the magnitude as corresponding PhysAngle.
	 *
	 * Interpretation
	 * \snippet test_type.cpp DoxyExampleAngle
	 */
	struct SpinAngle
	{
		//! 1/2 size, same direction as PhysAngle (default to null).
		engabra::g3::BiVector theBiv
			{engabra::g3::null<engabra::g3::BiVector>()};

		//! SpinAngle extracted from spinor (i.e. logarithm of the spinor).
		inline
		static
		SpinAngle
		from
			( engabra::g3::Spinor const & spin
			)
		{
			return SpinAngle{ engabra::g3::logG2(spin).theBiv };
		}

		//! SpinAngle with magnitude in closed range [-pi/2, pi/2].
		inline
		static
		SpinAngle
		principal
			( SpinAngle const & inAngle
			)
		{
			PhysAngle const physAngle{ 2. * inAngle.theBiv };
			return SpinAngle{.5 * PhysAngle::principal(physAngle).theBiv };
		}

	}; // SpinAngle


	/*! \brief Attitude of body frame with respect to reference frame.
	 *
	 * Note: The domain of the spinor, and coordiante system in which
	 *       its components are expressed is that of the reference
	 *       frame (with respect to which body attitudes are being
	 *       represented.
	 *
	 * The convention employed is that the attitude refers to that of
	 * the body coordinate frame. I.e., by example:
	 * \snippet test_type.cpp DoxyExampleChirality
	 */
	class Attitude
	{
		/*! \brief Spinor passive convention body wrt reference.
		 *
		 * Convention is:
		 * \arg x: is a vector in the reference frame (the domain)
		 * \arg y: is a vector in the body frame (the transform range)
		 * \arg y = exp(spinAngle) * x * exp(-spinAngle)
		 *
		 * Various optimizations are possible (or desireable for
		 * specific applications) such as caching spinor and or rotation
		 * matrix values (and perhaps also their inverses). However,
		 * For present purpose, it's most convenient to store the angle
		 * itself to provide a simple and clean representation. Also,
		 * this allows returning the physical angle withouth having
		 * to resolve ambiquities associated with cases in which the
		 * plane of rotation is fundamentally undefined.
		 */
		SpinAngle theSpinAngle{ engabra::g3::null<engabra::g3::BiVector>() };

	public:

		//! Construct a null instance
		inline
		explicit
		Attitude
			()
			: Attitude(SpinAngle{ engabra::g3::null<engabra::g3::BiVector>() })
		{ }

		//! Construct attitude of body matching this physical angle.
		inline
		explicit
		Attitude
			( PhysAngle const & physAngle
			)
			: Attitude(SpinAngle{ .5 * physAngle.theBiv })
		{ }

		/*! Construct attitude of body physically matching TWICE this spinAngle.
		 *
		 * NOTE: The spin angle is saved exactly as is. It can represent
		 *       rotations with arbitrarily large magnitudes (e.g. for
		 *       use in continuous tracking of a dynamic system).
		 *
		 * To constuct with spin angle limited to principal range - having
		 * spinor angle magnitude in the closed range [0,pi/2], construct
		 * as, e.g.:
		 * \verbatim
		 * Attitude const att{ SpinAngle::principal(spinAngle) };
		 * \endverbatim
		 */
		inline
		explicit
		Attitude
			( SpinAngle const & spinAngle
			)
			: theSpinAngle{ spinAngle }
		{ }

		/*! \brief Construct directly from a spinor
		 *
		 * The attitude is such that, for spinor, spinR, the constructed
		 * attitude instance operates identical to the canonical rotation
		 * formula. I.e.
		 * \verbatim
		 * Attitude const att(spinR);
		 * y = att(x)
		 * y = spinR * x * reverse(spinR)
		 * \endverbatim
		 */
		inline
		explicit
		Attitude
			( engabra::g3::Spinor const & spin
			)
			: Attitude(SpinAngle::from(spin))
		{ }

		//! True if this instance is not null
		inline
		bool
		isValid
			() const
		{
			return engabra::g3::isValid(theSpinAngle.theBiv);
		}

		/*! \brief Spinor representation of attitude
		 *
		 * Convention is:
		 * \arg x: is a vector in the reference frame (the domain)
		 * \arg y: is a vector in the body frame (the transform range)
		 * \arg y = spinor() * x * reverse(spinor())
		 */
		inline
		engabra::g3::Spinor
		spinor
			() const
		{
			return engabra::g3::exp(theSpinAngle.theBiv);
		}

		//! Spinor angle associated with this Attitude (half of physAngle());
		inline
		SpinAngle const &
		spinAngle
			() const
		{
			return theSpinAngle;
		}

		//! Physical angle associated with this Attitude (twice spinAngle()).
		inline
		PhysAngle
		physAngle
			() const
		{
			return PhysAngle{ 2. * theSpinAngle.theBiv };
		}

		//! Express vector in range(into) frame equiv to vecFrom in domain.
		inline
		engabra::g3::Vector
		operator()
			( engabra::g3::Vector const & vecFrom
			) const
		{
			using namespace engabra::g3;
			// Note: this can be optimized - e.g. Create a FastAttitude
			// class that constructs spinors (and/or matrices) for
			// subsequent use in transforming large quantities of data
			Spinor const spin{ spinor() };
			Vector const vecInto{ (spin * vecFrom * reverse(spin)).theVec };
			return vecInto;
		}

	}; // Attitude

	/*! \brief Rigid Body Location and Attitude represention in 3D.
	 *
	 * Conventions include:
	 * \arg Transformation represents the offset/attitude of the
	 *      coordinate systems (passive transformation convention).
	 * \arg Transformation parameters are all expressed in the
	 *      transformation domain (the reference coordinate system).
	 * \arg Interpreation is that of actions performed on the body
	 *      coordiante system in the order "translation and then rotate".
	 *
	 * Math convention is:
	 * \arg x: is the expression of a vector as it is represented
	 *         in the reference frame (the transformation domain).
	 * \arg t: is the translation vector (expressed in the reference
	 *         frame) and represents the amount by which the body
	 *         is translated (before being rotated).
	 * \arg y: is the expression of the same vector as it is represented
	 *         in the body frame (the transform range).
	 * \arg y = theSpin * (x - t) * reverse(theSpin) = theAtt(x-t)
	 *
	 * Note: All internal data members have values expressed in the
	 *       transformation domain (the reference coordiante system).
	 *       I.e., the components of #theAtt are expressed in the
	 *       same coordinate frame as are the components of #theLoc.
	 *
	 * Example:
	 * \snippet test_type.cpp DoxyExampleOrderTR
	 */
	struct Transform
	{
		/*! \brief Location of body expressed in reference system.
		 */
		engabra::g3::Vector theLoc{ engabra::g3::null<engabra::g3::Vector>() };

		/*! \brief Attitude of body with respect to reference frame.
		 */
		Attitude theAtt
			{ PhysAngle{ engabra::g3::null<engabra::g3::BiVector>() } };

		//! True if this instance is not null
		inline
		bool
		isValid
			() const
		{
			return
				(  engabra::g3::isValid(theLoc)
				&& theAtt.isValid()
				);
		}

		//! Express vector in range(into) frame equiv to vecFrom in domain.
		inline
		engabra::g3::Vector
		operator()
			( engabra::g3::Vector const & vecFrom
			) const
		{
			using namespace engabra::g3;
			return theAtt(vecFrom - theLoc);
		}

	}; // Transform


//
// == constant types
//

	/*! Component instances of object that support identity transformation.
	 *
	 * E.g. for
	 * \arg PhysAngle
	 * \arg SpinAngle
	 */
	template <typename Type>
	inline
	Type
	identity
		()
	{
		// as implemented here, zero parameter values provide identity
		return engabra::g3::zero<Type>();
	}

	//! Specialization for Attitude
	template <>
	inline
	Attitude
	identity
		()
	{
		// as implemented here, zero parameter values provide identity
		using namespace engabra::g3;
		return Attitude{ SpinAngle{ zero<BiVector>() } };
	}

	//! Specialization for Transform
	template <>
	inline
	Transform
	identity
		()
	{
		// as implemented here, zero parameter values provide identity
		using namespace engabra::g3;
		return Transform{ zero<Vector>(), identity<Attitude>() };
	}

	//! In general forward null object requests to Engabra
	template <typename Type>
	inline
	Type
	constexpr null
		()
	{
		return engabra::g3::null<Type>();
	}

	//! Provide explicit implementation for null<Attitude>
	template <>
	inline
	Attitude
	null
		()
	{
		using namespace engabra::g3;
		return Attitude(PhysAngle{ null<BiVector>() });
	}


	//! Provide explicit implementation for null<Transform>
	template <>
	inline
	Transform
	null
		()
	{
		return Transform{ null<Location>(), null<Attitude>() };
	}

//
// Validity
//

	//! Provide explicit implementation for isValid<Attitude>
	inline
	bool
	isValid
		( Attitude const & att
		)
	{
		return att.isValid();
	}

	//! Provide explicit implementation for isValid<Transform>
	inline
	bool
	isValid
		( Transform const & xform
		)
	{
		return xform.isValid();
	}

//
// Comparison
//

	//! True if member data values are same within tolerance
	inline
	bool
	nearlyEquals
		( PhysAngle const & physAngleA
		, PhysAngle const & physAngleB
		, double const & tol = std::numeric_limits<double>::epsilon()
		)
	{
		return engabra::g3::nearlyEquals
			(physAngleA.theBiv, physAngleB.theBiv, tol);
	}

	//! True if member data values are same within tolerance
	inline
	bool
	nearlyEquals
		( SpinAngle const & spinAngleA
		, SpinAngle const & spinAngleB
		, double const & tol = std::numeric_limits<double>::epsilon()
		)
	{
		return engabra::g3::nearlyEquals
			(spinAngleA.theBiv, spinAngleB.theBiv, tol);
	}

	//! True if member data values are same within tolerance
	inline
	bool
	nearlyEquals
		( Attitude const & attA
		, Attitude const & attB
		, double const & tol = std::numeric_limits<double>::epsilon()
		)
	{
		return engabra::g3::nearlyEquals
			(attA.spinAngle().theBiv, attB.spinAngle().theBiv, tol);
	}

	//! True if member data values are same within tolerance
	inline
	bool
	nearlyEquals
		( Transform const & xfmA
		, Transform const & xfmB
		, double const & tol = std::numeric_limits<double>::epsilon()
		)
	{
		return
			(  engabra::g3::nearlyEquals(xfmA.theLoc, xfmB.theLoc, tol)
			&& nearlyEquals(xfmA.theAtt, xfmB.theAtt, tol)
			);
	}



} // [rigibra]

//
// I/O
//

namespace
{
	//! Overload for putting PhysAngle to stream
	inline
	std::ostream &
	operator<<
		( std::ostream & ostrm
		, rigibra::PhysAngle const & physAngle
		)
	{
		using namespace engabra::g3;
		using namespace rigibra;
		ostrm << physAngle.theBiv
			<< "  principal: " << PhysAngle::principal(physAngle).theBiv;
		return ostrm;
	}

	//! Overload for putting SpinAngle to stream
	inline
	std::ostream &
	operator<<
		( std::ostream & ostrm
		, rigibra::SpinAngle const & spinAngle
		)
	{
		using namespace engabra::g3;
		using namespace rigibra;
		ostrm << spinAngle.theBiv
			<< "  principal: " << SpinAngle::principal(spinAngle).theBiv;
		return ostrm;
	}


	//! Overload for putting attitude spinor contents to stream.
	inline
	std::ostream &
	operator<<
		( std::ostream & ostrm
		, rigibra::Attitude const & att
		)
	{
		ostrm << "physAngle: " << att.physAngle();
		return ostrm;
	}

	//! Overload for putting attitude spinor contents to stream.
	inline
	std::ostream &
	operator<<
		( std::ostream & ostrm
		, rigibra::Transform const & xfm
		)
	{
		ostrm
			<< " loc: " << xfm.theLoc
			<< " att: " << xfm.theAtt
			;
		return ostrm;
	}

} // [anon]

#endif // Rigibra_type_INCL_
