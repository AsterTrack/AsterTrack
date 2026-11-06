/**
AsterTrack Optical Tracking System
Copyright (C) 2026 Seneral <seneral@seneral.dev> and contributors

This program is free software: you can redistribute it and/or modify
it under the terms of the GNU General Public License as published by
the Free Software Foundation, specifically version 3.

This program is distributed in the hope that it will be useful,
but WITHOUT ANY WARRANTY; without even the implied warranty of
MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the
GNU General Public License for more details.

You should have received a copy of the GNU General Public License
along with this program. If not, see <https://www.gnu.org/licenses/>.
*/

#include "detection.hpp"
#include "visualisation.hpp"
#include "blob/qpu_blob_tiled.hpp"
#include "blob/vpu_find_active_tiles.hpp"

#include <cstring>
#include <cassert>
#include <algorithm>
#include <unistd.h>

//#define BLOB_DEBUG
//#define BLOB_TRACE

#define CALCULATE_BOUNDS_EARLY

// Component data config
typedef uint8_t CompID; // Lower -> significantly better performance (cache size?), but limits MaxCompID
const CompID MaxCompID = (CompID)-1; // Max intermediate component ID - higher than final merged component count, 0 is reserved for none
typedef uint32_t TileIndex; // Index into all tiles of an image, 16bit may not be enough for high resolutions
typedef uint16_t TileID; // ID for stored tiles, limits MaxTileCount. Lower->better performance (cache size?)
TileID InvalidTile = (TileID)-1;

/* Structures  */

// Tile in blob mask
typedef uint32_t MaskTile;
// Tile as used for processing
struct Tile
{ // This should be packed by default
	uint16_t x, y;
	TileID t, l, r, b;
	MaskTile bytes;
	CompID compMap[8][4]; // TODO: Need 16-bit CompID, so turn this into 4-bit index into up to 8 local components?
	// Like:
	// CompID compTable[8];
	// uint8_t compIndex[16];
};
// Additional data for components
struct Comp
{
	uint32_t x, y;
	uint16_t ptCnt;
#ifdef CALCULATE_BOUNDS_EARLY
	Bounds2<uint16_t> bounds = {};
#endif
};

BlobDetection::BlobDetection(Vector2<int> maskSize, Vector2<int> maskOffset, uint32_t *bgBitmask, const BlobProcessingParameters &params)
{
	initialised = (cpuBGTileMaskStore.size() >= (maskSize.x()/8*maskSize.y()/8));
	if (!initialised) return;
	maskIndexSize = getVPUMaskIndexBufferSize(maskSize.prod());

	bitmaskSize = maskSize;
	// Tile is 4x8 pixels
	tileW = maskSize.x() / 8;
	tileH = maskSize.y() / 4;
	// Block is 5x1 tiles, or 20x8 pixels (for blockTiles=5)
	blkW = tileW;
	blkH = tileH / mskBlockTiles;
	// Number of tiles in a row of blocks (blockTiles rows of tiles interlaced)
	blkTileW = blkW*mskBlockTiles;

	// Mask doesn't span the full image due to processing margins, offset blob output into image space
	blobOffset = maskOffset;

	updateParams(params);

	// Setup resources used during blob detection
	blobCompMerge = new CompID[MaxCompID+1];
	blobCompData = new Comp[MaxCompID+1];
	blobMerge = new CompID[MaxCompID+1];
	//storedBackgroundMask.reset();
	cpuBGTileMask = &cpuBGTileMaskStore;
	// Already allocate backup bitmask for background calibration
	vpuBGBitmaskBackup.resize(bitmaskSize.prod()/32);
	// Background bitmask for VPU fetching, may be nullptr
	vpuBGBitmask = bgBitmask;
}

BlobDetection::~BlobDetection()
{
	if (!initialised) return;
	delete[](blobCompMerge);
	delete[](blobCompData);
	delete[](blobMerge);
	printf("-- Blob Detection Cleaned --\n");
}

void BlobDetection::updateParams(const BlobProcessingParameters &newParams)
{
	params = newParams;
	blobTiles.reserve(params.classification.maxTileCount);
}

/* Blob Detection */

static inline CompID resolveComponentMerge(CompID *blobCompMerge, CompID compID);

#define TILE_PARAMS(tileIndex) \
	uint32_t blkID = tileIndex / mskBlockTiles; \
	uint_fast8_t blkRow = tileIndex % mskBlockTiles; \
	uint_fast16_t blkX = blkID % blkW; \
	uint_fast16_t blkY = blkID / blkW; \
	uint16_t tX = blkX; \
	uint16_t tY = blkY*mskBlockTiles + blkRow;

template<bool CPU_BG>
void BlobDetection::registerBlobTile(const uint32_t *bitmask, TileIndex tile)
{
	MaskTile *maskTiles = (MaskTile*)bitmask;
	MaskTile *bgMaskTiles = (MaskTile*)vpuBGBitmask;
	TILE_PARAMS(tile)

	auto test_tile = [&](TileIndex bgTile, std::size_t bgIndex)
	{
		if constexpr (CPU_BG)
			return maskTiles[bgTile] && !cpuBGTileMask->test(bgIndex);
		else
			return (maskTiles[bgTile] & bgMaskTiles[bgTile]) != 0;
	};
	uint32_t bgIndex = (tY>>1)*tileW + tX;
	if (!test_tile(tile, bgIndex))
		return;

	TileID t = InvalidTile;
	TileID l = InvalidTile;
	// Now find any tiles to the top or left quickly
	if (blkRow > 0)
	{ // Quick way of finding top tile (bounded by 1)
		if (test_tile(tile-1, bgIndex-(tY&1? 0 : tileW)))
			t = blobTiles.size()-1;
	}
	else if (blkY > 0)
	{ // Very slow way, have to go to top row of blocks (bounded by blkTileW, 400 for 480p)
		if (test_tile(tile-blkTileW+mskBlockTiles-1, bgIndex-(tY&1? 0 : tileW)))
		{ // Have a top tile
			TileID max = blobTiles.size()-1;
			for (int i = 0; i < blkTileW; i++)
			{
				if (blobTiles[max-i].x == tX && blobTiles[max-i].y == tY-1)
				{
					t = max-i;
					break;
				}
			}
		}
	}
	if (blkX > 0)
	{ // Relatively fast way of finding left region (bounded by blockTiles)
		if (test_tile(tile-mskBlockTiles, bgIndex-1))
		{ // Have a left tile
			TileID max = blobTiles.size()-1;
			for (int i = 0; i < mskBlockTiles; i++)
			{
				if (blobTiles[max-i].y == tY && blobTiles[max-i].x == tX-1)
				{
					l = max-i;
					break;
				}
			}
		}
	}
#ifdef BLOB_TRACE
	printf("  Added region %d (%d, %d) with top %d and left %d\n", bgIndex, tX, tY, t, l);
#endif
	blobTiles.emplace_back(tX, tY, t, l, InvalidTile, InvalidTile, maskTiles[tile]);
}

void BlobDetection::fetchMaskRegionsCPU(const uint32_t *bitmask)
{
	MaskTile *maskTiles = (MaskTile*)bitmask;
	blobTiles.clear();

	// This loop is the most critical part of the performance.
	// It is expected to discard on the *ptr check the majority of the time
	// And yet, even with nothing on the image (empty loop), it takes 2ms on a Zero 2 (single core)

	uint64_t *max = (uint64_t*)(maskTiles+(tileW*tileH));
	uint64_t *ptr = (uint64_t*)__builtin_assume_aligned(maskTiles, 128); // Not sure if this helps much
	for (; ptr < max; ptr++)
	{
		if (*ptr)
		{ // Found dots in 64-Bit region, check each 32-Bit tile individually
			MaskTile *tile = (MaskTile*)ptr;
			if (*(tile+0))
				registerBlobTile<true>(maskTiles, (tile+0)-maskTiles);
			if (*(tile+1))
				registerBlobTile<true>(maskTiles, (tile+1)-maskTiles);
			if (blobTiles.size()+2 > params.classification.maxTileCount)
				break;
		}
	}

#ifdef BLOB_DEBUG
	printf("CPU fetched %d regions with blobs!\n", blobTiles.size());
#endif
}

void BlobDetection::fetchMaskRegionsVPU(const uint32_t *bitmask, const void *vpuMaskIndex)
{
	MaskTile *maskTiles = (MaskTile*)__builtin_assume_aligned(bitmask, 128); // Not sure if this helps much
	blobTiles.clear();

	int indexEntries = 0;
	for (VPU_MASK_INDEX *ptr = (VPU_MASK_INDEX*)vpuMaskIndex; *ptr != VPU_INDEX_TERM; ptr++)
	{
		indexEntries++;
		assert(indexEntries < maskIndexSize);
		uint32_t entry = *ptr;
		assert((entry+1) * VPU_INDEX_TILES <= tileW*tileH);
		for (int i = 0; i < VPU_INDEX_TILES; i++)
		{
			TileIndex tileIndex = entry * VPU_INDEX_TILES + i;
			if (maskTiles[tileIndex])
				registerBlobTile<false>(maskTiles, tileIndex);
		}
		if (blobTiles.size()+1 > params.classification.maxTileCount)
			break;
	}
#ifdef BLOB_DEBUG
	printf("VPU fetched %d regions from %d index entries!\n", (int)blobTiles.size(), indexEntries);
#endif
}

void BlobDetection::verifyMaskRegionsFetchVPU(const uint32_t *bitmask, const void *vpuMaskIndex)
{
	MaskTile *maskTiles = (MaskTile*)__builtin_assume_aligned(bitmask, 128); // Not sure if this helps much

	// NOTE: Won't work with background calibration, VPU will mask but CPU will not in this version
	uint32_t maxIndexEntry = (tileW*tileH) / VPU_INDEX_TILES;
	VPU_MASK_INDEX *ptr = (VPU_MASK_INDEX*)vpuMaskIndex;
	for (uint32_t entry = 0; entry < maxIndexEntry; entry++)
	{
		bool vpuMarkedLine = *ptr == entry;
		int found = 0;
		for (int i = 0; i < VPU_INDEX_TILES; i++)
		{
			TileIndex tileIndex = entry * VPU_INDEX_TILES + i;
			if (maskTiles[tileIndex])
				found++;
		}
		if (found != 0)
		{
			if (!vpuMarkedLine)
				printf("VPU did NOT mark line %d but found %d tiles!\n", entry, found);
		}
		else if (vpuMarkedLine)
			printf("VPU marked line %d but found nothing!\n", entry);
		if (vpuMarkedLine && *ptr != VPU_INDEX_TERM)
			ptr++;
	}
}

void BlobDetection::manualMasking(const uint8_t *image, uint32_t stride, uint32_t width, uint32_t height,
	uint32_t *bitmask, uint8_t thresholdCO, uint8_t diffCO, VisualisationLock vis)
{
	auto TestPixel = [&](int x, int y)
	{
		if (y < 0) return false; // May happen on first row
		uint8_t val = image[y*stride+x];
		if (val >= thresholdCO)
			return true; // Do edge test anyway for edgeMask
		if (val < diffCO)
			return false;
		// Check 5x5 minimum
		uint8_t min55 = val;
		for (int yy = std::max(0, y-2); yy < std::min<int>(height, y+3); yy++)
			for (int xx = std::max(0, x-2); xx < std::min<int>(width, x+3); xx++)
				min55 = std::min(min55, image[yy*stride+xx]);
		return ((val-min55) >= diffCO);
	};

	for (TileIndex tile = 0; tile < tileW*tileH; tile++)
	{
		TILE_PARAMS(tile)
		int pX = tX*8 + blobOffset.x();
		int pY = tY*4 + blobOffset.y();

		bitmask[tile] = 0;
		for (int x = 0; x < 8; x++)
		{
			for (int y = 0; y < 4; y++)
			{
				if (TestPixel(pX+x, pY+y))
				{
					bitmask[tile] |= 1 << DOTID(x,y);
					vis.write(pX+x, pY+y, 0xFF0000FF);
				}
			}
		}
	}
}

void BlobDetection::compareMasks(const uint32_t *bitmaskQPU, const uint32_t *bitmaskCPU, bool diffAsTiles)
{
	MaskTile *maskTilesQPU = (MaskTile*)__builtin_assume_aligned(bitmaskQPU, 128); // Not sure if this helps much
	MaskTile *maskTilesCPU = (MaskTile*)__builtin_assume_aligned(bitmaskCPU, 128); // Not sure if this helps much

	int differCnt = 0;
	int diffExpected = 0;
	int diffUnexpected = 0;
	for (TileIndex tile = 0; tile < tileW*tileH; tile++)
	{
		if (maskTilesCPU[tile] == maskTilesQPU[tile])
			continue;
		TILE_PARAMS(tile)

		bool expected = tY == 0 && maskTilesQPU[tile] == 0x0F0F0F0F;
		differCnt++;
		if (expected) diffExpected++;
		else diffUnexpected++;
		if (!expected && diffUnexpected < 20)
			printf("    Tile %d x %d differs! %u on cpu vs %u on qpu\n", tX, tY, maskTilesCPU[tile], maskTilesQPU[tile]);

		// No need for top or left tiles
		blobTiles.emplace_back(tX, tY, InvalidTile, InvalidTile, InvalidTile, InvalidTile, maskTilesCPU[tile] ^ maskTilesQPU[tile]);
	}
	printf("In total, %d tiles differed, of those %d expected and %d unexpected!\n", differCnt, diffExpected, diffUnexpected);
}

void BlobDetection::performCCL(std::vector<Cluster> &blobs)
{
	blobCompMerge[0] = 0; // Setup 'No Component' ID

	CompID compNum = 0; // Number of final components
	CompID compIndex = 0; // Number of intermediary components

	// Iterate over blob regions do connected component labeling
	for (int i = 0; i < blobTiles.size(); i++)
	{
		Tile *tile = &blobTiles[i];
		Tile *topTile = NULL, *leftTile = NULL;
		if (tile->t != InvalidTile)
		{
			topTile = &blobTiles[tile->t];
			topTile->b = i;
		}
		if (tile->l != InvalidTile)
		{
			leftTile = &blobTiles[tile->l];
			leftTile->r = i;
		}

#ifdef BLOB_TRACE
		printf("Tile %d / %d: T?%c, L?%c! -- State: %d(%d) components!\n", tile->x, tile->y, topTile? 'y' : 'n', leftTile? 'y' : 'n', compNum, compIndex);
#endif

		if (tile->bytes == 0xFFFFFFFF)
		{ // Optimization on large blobs
			auto updateComp = [this, &compNum](CompID compID, CompID comp)
			{ // Update compID with comp and merge to smallest if needed
				if (comp == 0) return compID;
				comp = resolveComponentMerge(blobCompMerge, comp);
				if (compID == 0) compID = comp;
				else if (comp < compID)
				{ // Merge compID with comp
					blobCompMerge[compID] = comp;
					compNum--;
					compID = comp;
				}
				else if (comp > compID)
				{ // Merge comp with CompID
					blobCompMerge[comp] = compID;
					compNum--;
				}
				return compID;
			};
			// Merge components among shared border with left and top
			CompID compID = 0;
			if (leftTile)
			{
				for (int y = 0; y < 4; y++)
					compID = updateComp(compID, leftTile->compMap[7][y]);
			}
			if (topTile)
			{
				for (int x = 0; x < 8; x++)
					compID = updateComp(compID, topTile->compMap[x][3]);
			}
			// If none shared, create new component
			if (compID == 0 && compIndex < MaxCompID)
			{
				compID = ++compIndex;
				blobCompMerge[compID] = compID;
				blobCompData[compID] = {};
				compNum++;
#ifdef BLOB_TRACE
				printf("Assigning new component ID %d!\n", (int)compID);
#endif
			}
			// Apply merged component to all cells
			memset(tile->compMap, compID, 4*8);
			// Update component data with new dots
			Comp *comp = &blobCompData[compID];
			comp->x += (tile->x*8*8 + 28)*4;
			comp->y += (tile->y*4*4 + 6)*8;
			comp->ptCnt += 8*4;
#ifdef CALCULATE_BOUNDS_EARLY
			comp->bounds.include(Bounds2<uint16_t>(tile->x*8, tile->y*4, tile->x*8+7+1, tile->y*4+3+1));
#endif
			continue;
		}

		//#pragma GCC unroll n
		// Do connected component labelling within 8x4 tile using connected components from top and left tiles
		for (int x = 0; x < 8; x++)
		{
			CompID top = topTile? topTile->compMap[x][3] : 0;

			for (int y = 0; y < 4; y++)
			{
				CompID compID = 0;
				if (DOT(tile->bytes, x, y))
				{ // Dot at current pixel
					CompID left = 0;
					if (x > 0) left = tile->compMap[x-1][y];
					else if (leftTile) left = leftTile->compMap[7][y];

					if (top != 0 && left != 0)
					{ // Two connected dots, assign and make sure both are merged
						CompID topComp = resolveComponentMerge(blobCompMerge, top);
						CompID leftComp = resolveComponentMerge(blobCompMerge, left);

						if (leftComp != topComp)
						{ // Separated components connected through this dot, merge components
							if (topComp > leftComp)
								blobCompMerge[topComp] = compID = leftComp;
							else
								blobCompMerge[leftComp] = compID = topComp;
							compNum--;
#ifdef BLOB_TRACE
							printf("Merging %d (%d) into %d (%d) at pos %d/%d!\n", left, leftComp, top, topComp, x, y);
#endif
						}
						else
							compID = topComp;
					}
					else if (top == 0 && left == 0)
					{ // No connected components from top or left, assign new component
						if (compIndex < MaxCompID)
						{
							compID = ++compIndex;
							blobCompMerge[compID] = compID;
							blobCompData[compID] = {};
							compNum++;
#ifdef BLOB_TRACE
							printf("Assigning new component ID %d!\n", (int)compID);
#endif
						}
					}
					else
					{ // One connected component to assign to
						compID = resolveComponentMerge(blobCompMerge, top | left);
					}
					// Update component data with new dot
					uint16_t dotX = tile->x * 8 + x, dotY = tile->y * 4 + y;
					Comp *comp = &blobCompData[compID];
					comp->x += dotX;
					comp->y += dotY;
					comp->ptCnt++;
#ifdef CALCULATE_BOUNDS_EARLY
					comp->bounds.include(Bounds2<uint16_t>(dotX, dotY, dotX+1, dotY+1));
#endif
				}

				// Assign component ID
				top = compID;
				tile->compMap[x][y] = compID;
			}
		}
	}

	// Compile clusters for merged components
	// Assumption: blobCompMerge[i] <= i -- e.g. the true ID comes before the merged IDs
	// NOTE: Moving blobCompMerge from 1-based CompID (mapping into itself) to 0-based index (mapping into blobMerge/tempBlobs)!
	static std::vector<Cluster> tempBlobs;
	tempBlobs.clear();
	tempBlobs.reserve(compNum);
	for (int i = 1; i <= compIndex; i++)
	{
		assert(blobCompMerge[i] <= i);
		if (blobCompMerge[i] == i)
		{ // Claim cluster index
			blobCompMerge[i] = tempBlobs.size();
			tempBlobs.emplace_back(
				(float)blobCompData[i].x, (float)blobCompData[i].y,
#ifdef CALCULATE_BOUNDS_EARLY
				blobCompData[i].bounds,
#else
				Bounds2<uint16_t>(),
#endif
				blobCompData[i].ptCnt
			);
		}
		else
		{ // Copy cluster index from previous merged components
			int b = blobCompMerge[i] = blobCompMerge[blobCompMerge[i]]; // NOTE: Moving from 1-based index to 0-based index!
			tempBlobs[b].centroid.x() += blobCompData[i].x;
			tempBlobs[b].centroid.y() += blobCompData[i].y;
			tempBlobs[b].ptCnt += blobCompData[i].ptCnt;
#ifdef CALCULATE_BOUNDS_EARLY
			tempBlobs[b].bounds.include(blobCompData[i].bounds);
#endif
		}
	}
	assert(tempBlobs.size() == compNum);

	for (int i = 0; i < tempBlobs.size(); i++)
	{
		tempBlobs[i].centroid.x() /= tempBlobs[i].ptCnt;
		tempBlobs[i].centroid.y() /= tempBlobs[i].ptCnt;
	}

#ifdef BLOB_DEBUG
	printf("Found %d initial merged components, with max %d, list %d!\n", compNum, compIndex, (int)blobs.size());
#endif

	blobs.clear();
	mergeSatellites(tempBlobs, blobs);

	// Apply blob merge indirection directly
	for (int i = 1; i <= compIndex; i++)
		blobCompMerge[i] = blobMerge[blobCompMerge[i]];

	postProcessBlobs(blobs);

#ifdef BLOB_DEBUG
	printf("Found %d blobs from %d initial blobs!\n", blobs.size(), compNum);
#endif
}

void BlobDetection::mergeSatellites(std::vector<Cluster> &tempBlobs, std::vector<Cluster> &blobs)
{
	auto &sat = params.ccl.satellites;
	if (sat.handle == 0)
	{
		blobs.clear();
		blobs.reserve(tempBlobs.size());
		for (int i = 0; i < tempBlobs.size(); i++)
		{
			auto &blob = tempBlobs[i];
			if (blob.ptCnt < params.filtering.blobTinyThreshold) continue; // Too small to be a reasonable blob

	#ifdef BLOB_TRACE
			printf("Cluster %d has size %f around %f / %f  with %d dots!\n",
				i, blob.size, blob.centroid.x(), blob.centroid.y(), (int)blob.ptCnt);
	#endif

			// Setup as actual blob
			blobs.push_back(std::move(blob));
			blobMerge[i] = blobs.size();
		}
		tempBlobs.clear();
	}

	// Create sorted mapping
	std::vector<int> sortOrder(tempBlobs.size());
	for (int i = 0; i < tempBlobs.size(); i++)
	{
		blobMerge[i] = i;
		sortOrder[i] = i;
	}
	std::partial_sort(sortOrder.begin(), sortOrder.begin() + std::min(100, (int)sortOrder.size()), sortOrder.end(),
		[&](const int &a, const int &b) -> bool { return tempBlobs[a].ptCnt > tempBlobs[b].ptCnt; });

	
	// Finalize clusters
	blobs.clear();
	blobs.reserve(tempBlobs.size());
	for (int i = 0; i < sortOrder.size(); i++)
	{
		int index = sortOrder[i];
		if (index < 0) continue; // Already claimed
		if (tempBlobs[index].ptCnt < params.filtering.blobTinyThreshold) 
		{ // Too small to be a reasonable blob, may still be merged as satellite
			blobMerge[index] = 0;
			continue;
		}

		// Setup as actual blob
		blobs.push_back(std::move(tempBlobs[index]));
		blobMerge[index] = blobs.size();
		Cluster &cluster = blobs[blobMerge[index]-1];

		if (tempBlobs[index].ptCnt < sat.minPointsMain) continue; // Too small to have satellites

#ifdef CALCULATE_BOUNDS_EARLY
		Bounds2<float> bounds;
#else
		Vector3<float> circle;
#endif
		auto updateArea = [&]()
		{
			// Extend range factor
			float s = sat.extendFactor;

#ifdef CALCULATE_BOUNDS_EARLY
			bounds = cluster.bounds.cast<float>();
			bounds.extendBy(bounds.extends()/2.0f * (s - 1.0f));
#else // Use circle approximation
			circle = cluster.centroid.homogeneous();
			circle.z() = std::sqrt((float)cluster.ptCnt / M_PI) * s;
#endif
		};
		updateArea();

//		printf("Cluster %d at pos %f / %f had %d dots!\n", i, cluster.centroid.x(), cluster.centroid.y(), (int)cluster.ptCnt);
//		printf("Cluster %d had bounds %d/%d/%d/%d!\n", i, cluster.bounds.minX, cluster.bounds.maxX, cluster.bounds.minY, cluster.bounds.maxY);
//		printf("Cluster %d searches around %f / %f with circle of size %f!\n", i, circle.x(), circle.y(), circle.z());

		// Attempt to merge with smaller blobs (later in sort order) that are closeby (satellite artifacts)
		int satellites = 0;
		for (int j = i+1; j < sortOrder.size(); j++)
		{
			int candIndex = sortOrder[j];
			if (candIndex < 0) continue; // Already claimed

			const Cluster &cand = tempBlobs[candIndex];
			if (cand.ptCnt > sat.maxPointsSatellite || cand.ptCnt*sat.minAdvantage > cluster.ptCnt)
				continue; // Not small enough to be a satellite

#ifdef CALCULATE_BOUNDS_EARLY
			if (!bounds.includes(cand.centroid.head<2>()))
				continue;
#else
			if ((cand.centroid.head<2>() - circle.head<2>()).squaredNorm() > circle.z()*circle.z())
				continue;
#endif
			satellites++;
			if(sat.handle == 1)
			{ // Discard satellite
				blobMerge[candIndex] = 0;
				sortOrder[j] = -1;
			}
			else if (sat.handle == 2)
			{ // Merge satellite
				blobMerge[candIndex] = blobMerge[index];
				sortOrder[j] = -1;
				// Update centroid
				int totalCnt = cluster.ptCnt + cand.ptCnt;
				cluster.centroid = (cluster.centroid * cluster.ptCnt + cand.centroid * cand.ptCnt) * (1.0f/totalCnt);
				cluster.ptCnt = totalCnt;
	#ifdef CALCULATE_BOUNDS_EARLY
				cluster.bounds.include(cand.bounds);
	#endif
				// Update search area
				updateArea();
			}
		}

#ifdef BLOB_TRACE
		printf("Cluster %d has size %f around %f / %f  with %d dots, had %d satellites!\n",
			i, cluster.size, cluster.centroid.x(), cluster.centroid.y(), (int)cluster.ptCnt, satellites);
#endif
	}
	tempBlobs.clear();
}

void BlobDetection::postProcessBlobs(std::vector<Cluster> &blobs)
{
	for (Cluster &cluster : blobs)
	{
		// Offset blob coordinates by mask offset
		cluster.centroid.head<2>() += blobOffset.cast<float>();
#ifdef CALCULATE_BOUNDS_EARLY
		cluster.bounds.min += blobOffset.cast<uint16_t>();
		cluster.bounds.max += blobOffset.cast<uint16_t>();
#endif

		// Approximate blob size if it was a circle
#ifdef CALCULATE_BOUNDS_EARLY
		cluster.size = cluster.bounds.extends().maxCoeff()/2.0f;
#else
		cluster.size = std::sqrt((float)cluster.ptCnt / M_PI);
#endif
	}

	// Fill clusters dots and edge arrays (and bounds if not CALCULATE_BOUNDS_EARLY)
	for (Cluster &cluster : blobs)
	{
		cluster.dots.reserve(cluster.ptCnt);
		if (cluster.ptCnt >= params.classification.refinementLower && cluster.ptCnt < params.classification.refinementUpper)
		{ // Overestimate, have plenty of memory but no time to reallocate
			cluster.edge.reserve(cluster.ptCnt*2 + 20);
		}
	}
	for (int i = 0; i < blobTiles.size(); i++)
	{
		Tile *tile = &blobTiles[i];
		for (int x = 0; x < 8; x++)
		{
			for (int y = 0; y < 4; y++)
			{
				CompID compID = tile->compMap[x][y];
				if (compID == 0) continue; // Not in mask
				CompID clusterID = blobCompMerge[compID];
				if (clusterID == 0) continue; // Blob was ignored
				Cluster *cluster = &blobs[clusterID-1];

				// Add dot to cluster
				Vector2<uint16_t> dot(tile->x * 8 + x + blobOffset.x(), tile->y * 4 + y + blobOffset.y());
				cluster->dots.push_back(dot);

				if (cluster->ptCnt >= params.classification.refinementLower && cluster->ptCnt < params.classification.refinementUpper)
				{ // Test for edge case
					bool isEdge = false;
					if (!isEdge)
					{
						if (x > 0) isEdge = !tile->compMap[x-1][y];
						else isEdge = (tile->l == InvalidTile) || (!blobTiles[tile->l].compMap[7][y]);
					}
					if (!isEdge)
					{
						if (x < 7) isEdge = !tile->compMap[x+1][y];
						else isEdge = (tile->r == InvalidTile) || (!blobTiles[tile->r].compMap[0][y]);
					}
					if (!isEdge)
					{
						if (y > 0) isEdge = !tile->compMap[x][y-1];
						else isEdge = (tile->t == InvalidTile) || (!blobTiles[tile->t].compMap[x][3]);
					}
					if (!isEdge)
					{
						if (y < 3) isEdge = !tile->compMap[x][y+1];
						else isEdge = (tile->b == InvalidTile) || (!blobTiles[tile->b].compMap[x][0]);
					}
					if (isEdge)
					{ // Add to edges array
						cluster->edge.push_back(dot);
					}
				}

#ifndef CALCULATE_BOUNDS_EARLY
				cluster->bounds.include(Bounds2<uint16_t>(dot.x(), dot.y(), dot.x()+1, dot.y()+1));
#endif
			}
		}
	}
}

static inline CompID resolveComponentMerge(CompID *blobCompMerge, CompID compID)
{
	CompID id = blobCompMerge[compID];
	if (id != blobCompMerge[id])
	{ // Resolve recursive merge hierarchy
		do id = blobCompMerge[id];
		while (id != blobCompMerge[id]);
		// Update all components on the way
		CompID idIt = compID, idNxt;
		do
		{
			idNxt = blobCompMerge[idIt];
			blobCompMerge[idIt] = id;
			idIt = idNxt;
		}
		while (blobCompMerge[idIt] != id);
	}
	return id;
}

/* Automatic Background Calibration */

void BlobDetection::initBackgroundCalibration()
{
	cpuBGTileMaskTemp.reset();
	cpuBGTileMask = &cpuBGTileMaskTemp;

	if (vpuBGBitmask)
	{ // Backup existing VPU-side background bitmask, then reset it
		memcpy(vpuBGBitmaskBackup.data(), vpuBGBitmask, bitmaskSize.prod()/8);
		memset(vpuBGBitmask, 0xFF, bitmaskSize.prod()/8);
	}
}
void BlobDetection::resetBackgroundCalibration()
{
	cpuBGTileMaskTemp.reset();
	cpuBGTileMaskStore.reset();
	cpuBGTileMask = &cpuBGTileMaskTemp;

	if (vpuBGBitmask)
	{ // Reset both VPU-side background bitmasks
		memset(vpuBGBitmaskBackup.data(), 0xFF, bitmaskSize.prod()/8);
		memset(vpuBGBitmask, 0xFF, bitmaskSize.prod()/8);
	}
}
void BlobDetection::retryBackgroundCalibration()
{
	cpuBGTileMaskTemp.reset();

	if (vpuBGBitmask)
	{ // Reset used VPU-side background bitmask, but not backup
		memset(vpuBGBitmask, 0xFF, bitmaskSize.prod()/8);
	}
}
void BlobDetection::acceptBackgroundCalibration()
{
	cpuBGTileMaskStore = cpuBGTileMaskTemp;
	cpuBGTileMaskTemp.reset();
	cpuBGTileMask = &cpuBGTileMaskStore;

	if (vpuBGBitmask)
	{ // Copy as backup of VPU-side background bitmask
		memcpy(vpuBGBitmaskBackup.data(), vpuBGBitmask, bitmaskSize.prod()/8);
	}
}
void BlobDetection::discardBackgroundCalibration()
{
	cpuBGTileMask = &cpuBGTileMaskStore;

	if (vpuBGBitmask)
	{ // Restore backed up VPU-side background bitmask
		memcpy(vpuBGBitmask, vpuBGBitmaskBackup.data(), bitmaskSize.prod()/8);
	}
}
void BlobDetection::updateBackgroundCalibration(std::vector<uint32_t> &bgTiles, int bgTileSize)
{ // Add all tiles that had a blob on them to the background mask
	auto getTileIndex = [this](uint16_t x, uint16_t y) -> TileIndex
	{
		uint16_t blkX = x;
		uint16_t blkY = y / mskBlockTiles;
		uint16_t blkRow = y % mskBlockTiles;
		uint32_t blkID = blkY * blkW + blkX;
		return blkID * mskBlockTiles + blkRow;
	};
	bgTiles.reserve(blobTiles.size()*32/(bgTileSize*bgTileSize));
	for (int i = 0; i < blobTiles.size(); i++)
	{
		Tile *tile = &blobTiles[i];
		int cpuBGTileIndex = (tile->y/2)*tileW + tile->x;
		if (!cpuBGTileMaskTemp.test(cpuBGTileIndex))
			cpuBGTileMaskTemp.set(cpuBGTileIndex);

		// Register new tiles
		if (bgTileSize == 8)
		{
			bgTiles.push_back((tile->y/2)*tileW + tile->x);
		}
		else if (bgTileSize == 4)
		{
			if (tile->bytes & 0x55555555)
				bgTiles.push_back(tile->y * tileW*2 + tile->x*2 + 0);
			if (tile->bytes & 0xAAAAAAAA)
				bgTiles.push_back(tile->y * tileW*2 + tile->x*2 + 1);
		}
		else if (bgTileSize == 1)
		{
			for (int y = 0; y < 4; y++)
				for (int x = 0; x < 8; x++)
					if (DOT(tile->bytes, x, y))
						bgTiles.push_back((tile->y*4 + y) * bitmaskSize.x() + (tile->x*8 + x));
		}

		if (!vpuBGBitmask) continue;
		else if (bgTileSize == 8)
		{
			TileIndex tileIndexLo = getTileIndex(tile->x, (tile->y/2)*2+0);
			TileIndex tileIndexHi = getTileIndex(tile->x, (tile->y/2)*2+1);
			vpuBGBitmask[tileIndexLo] = 0; // Remove entire block from bitmask
			vpuBGBitmask[tileIndexHi] = 0; // Remove entire block from bitmask
		}
		else if (bgTileSize == 4)
		{
			TileIndex tileIndex = getTileIndex(tile->x, tile->y);
			if (tile->bytes & 0x55555555)
				vpuBGBitmask[tileIndex] &= ~0x55555555;
			if (tile->bytes & 0xAAAAAAAA)
				vpuBGBitmask[tileIndex] &= ~0xAAAAAAAA;
		}
		else if (bgTileSize == 1)
		{
			TileIndex tileIndex = getTileIndex(tile->x, tile->y);
			vpuBGBitmask[tileIndex] &= ~tile->bytes; // Remove bits from bitmask
		}
	}

	// Sort, both tiles themselves and pixels within tiles have a block pattern
	std::sort(bgTiles.begin(), bgTiles.end());
	if (bgTileSize == 8) // May have a few duplicates as it covers two tiles
		bgTiles.erase(std::unique(bgTiles.begin(), bgTiles.end()), bgTiles.end());
}