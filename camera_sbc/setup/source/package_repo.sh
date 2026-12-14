#!/bin/bash

# Download, verify, and install a single package.
# Copies the .tcz, .md5.txt, and .dep files to PKG_PATH.
# Reads global REPO_URL, PKG_PATH and optionally REPO_UPDATE
install_package()
{
	local pkg=$1
	local url="$REPO_URL/tcz/$pkg"
	if [[ "$pkg" = "" || -f "$PKG_PATH/$pkg" ]]; then
		return 0
	fi
	echo "Installing package $pkg from $url"

	if [[ "$REPO_UPDATE" != "skip_updates" ]]; then

		# Download package if not already there
		wget -N -q --show-progress "$url"
		wget -q "$url.md5.txt" -O "$pkg.md5.txt"
		wget -q "$url.dep" -O "$pkg.dep"
		if [[ ! -f "$pkg" || ! -f "$pkg.md5.txt" || ! -f "$pkg.dep" ]]; then
			echo "Failed to download $pkg or its hash and dependency list!"
			return 1
		fi
	else
		if [[ ! -f "$pkg" || ! -f "$pkg.md5.txt" || ! -f "$pkg.dep" ]]; then
			echo "Assumed $pkg, including hash and dependency list, to be downloaded already, but can't find it! Consider removing skip_updates option."
			return 1
		fi
	fi

	# Verify MD5 checksum
	local MD5=$(md5sum "$pkg")
	if [[ $(cat "$pkg.md5.txt") != $MD5 ]]; then
		# Delete package and stop script if MD5 sum is wrong
		rm -f "$pkg" "$pkg.md5.txt" "$pkg.dep"
		echo "Could not install $pkg, MD5 mismatch! Perhaps the package was previously downloaded from a different repository?"
		return 1
	fi

	# Copy package to TCE folder
	cp "$pkg" "$PKG_PATH/" ||
		(echo "Failed to copy package $pkg to $PKG_PATH/" & return 1)
	cp "$pkg.md5.txt" "$PKG_PATH/" ||
		(echo "Failed to copy md5 of $pkg to $PKG_PATH/" & return 1)
	cp "$pkg.dep" "$PKG_PATH/"

	# Record dependencies to be handled in the next iteration
	DEPENDENCIES="$DEPENDENCIES $(cat "$pkg.dep")"
	INSTALLED="$INSTALLED $pkg"
	return 0
}

# Recursively download, verify, and install all packages passed and all their dependencies.
# Reads global REPO_URL, PKG_PATH, KERNEL, ARCHS and optionally REPO_UPDATE
install_dependencies()
{
	# ToDo-list modified by install_package
	DEPENDENCIES=$1
	# Recursively download, verify, and install dependencies
	while [[ -n "$DEPENDENCIES" ]]; do
		local PACKAGES=$DEPENDENCIES
		DEPENDENCIES=

		for pkgname in $PACKAGES; do

			# Check if already installed
			if [[ -f "$PKG_PATH/$pkgname" ]]; then
				continue
			fi

			# If package name contains KERNEL keyword, replace with our kernel (or any other)
			if [[ "$pkgname" == *KERNEL* ]]; then
				for arch in "${ARCHS[@]}"; do
					local pkg_k=$(echo "$pkgname" | sed "s/KERNEL/$KERNEL$arch/")
					local pkg_r=$(grep "^$pkg_k$" "repo.txt")
					if [[ "$pkg_r" = "" ]]; then
						echo "WARNING: Found no $pkg_k package in repository!"
					else
						install_package "$pkg_r"
						if [[ $? -ne 0 ]]; then
							return 1
						fi
					fi
				done
			else
				install_package "$pkgname"
				if [[ $? -ne 0 ]]; then
					return 1
				fi
			fi
		done
	done
}