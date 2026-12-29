//
// MIT License
//
// Copyright (c) 2026 Stellacore Corporation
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


#pragma once

/*! \file
\brief Contains data types used in rigibra::align

Example:
\snippet test_align.cpp DoxyExample01

*/


#include <type.hpp>

#include <iostream>
#include <sstream>


namespace rigibra
{

namespace align
{

	//! A directional element to be as close as possible after alignment.
	template <typename VecBivType>
	struct From
	{
		VecBivType const theItem{};

	}; // From

	//! A directional element to be as close as possible after alignment.
	template <typename VecBivType>
	struct Into
	{
		VecBivType const theItem{};

	}; // Into

	//! A pair of corresponding direction elements (Vectors,Bivectors)
	template <typename VecBivType>
	struct PairFromInto
	{
		From<VecBivType> const theFrom{};
		Into<VecBivType> const theInto{};

		inline
		VecBivType
		from
			() const
		{
			return theFrom.theItem;
		}

		inline
		VecBivType
		into
			() const
		{
			return theInto.theItem;
		}

	}; // PairFromInto

	//! A directional element that will be *exactly* coincident after alignment.
	template <typename VecBivType>
	struct ExactPair : public PairFromInto<VecBivType>
	{
		inline
		explicit
		ExactPair
			( From<VecBivType> const & from
			, Into<VecBivType> const & into
			)
			: PairFromInto<VecBivType>{ from, into }
		{ }

		inline
		explicit
		ExactPair
			( Into<VecBivType> const & into
			, From<VecBivType> const & from
			)
			: PairFromInto<VecBivType>{ from, into }
		{ }

	}; // ExactPair

	//! A directional element to be as close as possible after alignment.
	template <typename VecBivType>
	struct ClosePair : public PairFromInto<VecBivType>
	{
		inline
		explicit
		ClosePair
			( From<VecBivType> const & from
			, Into<VecBivType> const & into
			)
			: PairFromInto<VecBivType>{ from, into }
		{ }

		inline
		explicit
		ClosePair
			( Into<VecBivType> const & into
			, From<VecBivType> const & from
			)
			: PairFromInto<VecBivType>{ from, into }
		{ }

	}; // ClosePair




} // [align]

} // [rigibra]

namespace
{
	template <typename Type>
	inline
	std::ostream &
	operator<<
		( std::ostream & ostrm
		, rigibra::align::From<Type> const & from
		)
	{
		ostrm << from();
		return ostrm;
	}

	template <typename Type>
	inline
	std::ostream &
	operator<<
		( std::ostream & ostrm
		, rigibra::align::Into<Type> const & into
		)
	{
		ostrm << into();
		return ostrm;
	}

	template <typename Type>
	inline
	std::ostream &
	operator<<
		( std::ostream & ostrm
		, rigibra::align::PairFromInto<Type> const & pair
		)
	{
		std::ostringstream oss;
		oss
			<< "Into: " << pair.intoDir()
			<< "  "
			<< "From: " << pair.fromDir()
			;
		ostrm << oss.str();
		return ostrm;
	}

} // [anon]


