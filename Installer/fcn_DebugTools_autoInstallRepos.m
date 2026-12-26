function fcn_DebugTools_autoInstallRepos(...
	dependencyURLs, dependencySubfolders, varargin)
%% fcn_DebugTools_autoInstallRepos
% MATLAB package installer from URL
%
% fcn_DebugTools_autoInstallRepos automatically installs GitHub repos. Each
% repo is specified by a URL pointing to the GitHub site.
%
% For each repo, GitHub is queried to determine the latest version of that
% repo. The Utilities folder, if it exists, is queried to determine if the
% latest version is installed. If the folder name matches the latest
% release, the installation is skipped. To install a repo again from
% scratch, delete its folder in Utilities first.
%
% For all installations, by default, the DebugTools latest release is
% always checked and installed if it is not the latest version. After
% install, this function, fcn_DebugTools_autoInstallRepos, is copied into
% the Functions folder so that this function can be called in code releases
% even without DebugTools installed yet.
%
% All installs are pulled from the latest version (as a zip file) into a
% default local subfolder, "Utilities", under the root folder. The install
% process also adds either the package subfoder or any specified
% sub-subfolders to the MATLAB path.
%
% If the Utilities folder does not exist, it is created.
%
% If the specified code package folder and all subfolders already exist,
% the package is not installed. Otherwise, the folders are created as
% needed, and the package is installed.
%
% If one does not wish to put these codes in different directories, the
% function can be easily modified with strings specifying the
% desired install location.
%
% For path creation, if the "DebugTools" package is being installed, the
% code installs the package, then shifts temporarily into the package to
% complete the path definitions for MATLAB. If the DebugTools is not
% already and/or successfully installed, an error is thrown as these tools
% are needed for the path creation.
%
% The code can be called again at any time, also after another repo was
% used in the same MATLAB: it looks in this repo's Utilities folder each
% time, installs only what is missing or out of date, and puts the folders
% on the path (about 1 second when nothing is new).
%
% FORMAT:
%
%      fcn_DebugTools_autoInstallRepos(...
%           dependency_name, ...
%           dependencySubfolders, ...
%           dependencyURLs)
%
% INPUTS:
%
%      dependencyURLs: a cell array of the URLs pointing to the repo
%      location(s).
%
%      dependencySubfolders: in addition to the package subfoder, a list
%      of any specified sub-subfolders to the MATLAB path. Leave blank to
%      add only the package subfolder to the path. See the example in the
%      test script.
%
%      (OPTIONAL INPUTS)
%
%      flagForceInstalls: no longer used; any value gives the same result.
%      It is kept so that existing calls still work.
%
%      figNum: a figure number to plot results. If set to -1, skips any
%      input checking or debugging, no figures will be generated, and sets
%      up code to maximize speed. As well, if given, this forces the
%      variable types to be displayed as output and as well makes the input
%      check process verbose
%
% OUTPUTS:
%
%      (none into workspace - installs files into Utilities subfolder)
%
% DEPENDENCIES:
%
%      This code will automatically get dependent files from the internet,
%      but of course this requires an internet connection. If the
%      DebugTools are being installed, it does not require any other
%      functions. But for other packages, it uses the following from the
%      DebugTools library: fcn_INTERNAL_addSubdirectoriesToPath
%
% EXAMPLES:
%      See: script_test_fcn_DebugTools_autoInstallRepos
%
% (another example)
%
% % Define the name of subfolder to be created in "Utilities" subfolder
% dependency_name = 'DebugTools_v2023_01_18';
%
% % Define sub-subfolders that are in the code package that also need to be
% % added to the MATLAB path after install; the package install subfolder
% % is NOT added to path. OR: Leave empty ({}) to only add
% % the subfolder path without any sub-subfolder path additions.
% dependencySubfolders = {'Functions','Data'};
%
% % Define a universal resource locator (URL) pointing to the zip file to
% % install. For example, here is the zip file location to the Debugtools
% % package on GitHub:
% dependencyURLs = 'https://github.com/ivsg-psu/Errata_Tutorials_DebugTools/blob/main/Releases/DebugTools_v2023_01_18.zip?raw=true';
%
% % Call the function to do the install
% fcn_DebugTools_autoInstallRepos(dependency_name, dependencySubfolders, dependencyURLs)
%
% This function was written on 2023_01_23 by S. Brennan
% Questions or comments? sbrennan@psu.edu
%
% IVSG template: function v1.0 (2026-11-29)

% REVISION HISTORY:
%
% 2025_11_10 by Sean Brennan, sbrennan@psu.edu
% - wrote the code originally
%
% 2025_11_16 by Sean Brennan, sbrennan@psu.edu
% - Improved error handling. Made warnings verbose for EVERY error call.
%
% 2025_11_20 by Sean Brennan, sbrennan@psu.edu
% - Formatted revision lists to Markdown format
% - Fixed variable naming for clarity:
%   % * fig_+num to figNum
% - Updated docstrings to point to test script
%
% 2026_01_21 by Aneesh Batcu, abb6486@psu.edu
% - In fcn_DebugTools_autoInstallRepos
%   % * Modified a few lines to make Installer compatible for MAC
%   % * Main difference: Macs require * as query instead of *.* because the
%   %   % finder keeps files that have only extensions but no name, like
%   %   % ".something". Similarly, all rmdir commands require 's' for
%   %   % sequential removes because MAC folders may contain subfolders
%
% 2026_01_25 by Sean Brennan, sbrennan@psu.edu
% - In fcn_DebugTools_autoInstallRepos
%   % * Fixed bug on line 343 where utilities_dir variable called but not
%   %   % defined. Now directoryPath variable used
%   % * Added input checking
%
% 2026_03_24 by Sean Brennan, sbrennan@psu.edu
% - In fcn_DebugTools_autoInstallRepos
%   % * Updated version of DebugTools so it will auto-install correctly
%
% 2026_10_01 by Sean Brennan, sbrennan@psu.edu
% - In fcn_DebugTools_autoInstallRepos
%   % * Updated flags to allow Linux/Unix usage
%   % * Updated default installer to current version
%
% 2026_11_14 by Sean Brennan, sbrennan@psu.edu
% - In fcn_DebugTools_autoInstallRepos
%   % * Major restructuring and rewrite to avoid internet usage
%   % * Automatically recovers previously installed packages if no internet
%   % * Confirms current packages are up-to-date if there is internet
%   % * If current package is up-to-date, does not install
%
% 2026_11_14b by Sean Brennan, sbrennan@psu.edu
% - In fcn_DebugTools_autoInstallRepos
%   % * Fixed bug where dependency_name was not updated correctly
%
% 2026_11_14c by Sean Brennan, sbrennan@psu.edu
% - In fcn_DebugTools_autoInstallRepos
%   % * Moved fcn_INTERNAL_addSubdirectoriesToPath internally to avoid
%   %   % issues with unrecognized function calls
%   % * Fixed several other exposed DebugTool calls with INTERNAL copies
% 
% 2026_11_16 by Sean Brennan, sbrennan@psu.edu
% - In fcn_DebugTools_autoInstallRepos
%   % * Changed default URL to Google's DNS to avoid issues with MacOS,
%   %   % within fcn_INTERNAL_isThisComputerOnline (same change as in external
%   %   % function)
% 
% 2026_11_17 by Sean Brennan, sbrennan@psu.edu
% - In fcn_DebugTools_autoInstallRepos
%   % * Updated fcn_INTERNAL_isThisComputerOnline
%   % * Same change as in external function
%
% 2026_12_03 by Sean Brennan, sbrennan@psu.edu (drafted with Claude)
% - In fcn_DebugTools_autoInstallRepos
%   % * BUG FIX: offline Macs were called online by the installer's
%   %   % online check (fcn_INTERNAL_isThisComputerOnline), so it tried to
%   %   % download instead of using the installed packages. Now the same
%   %   % logic as fcn_DebugTools_isThisComputerOnline (2026_12_02): the
%   %   % ping uses each system's own command (new
%   %   % fcn_INTERNAL_isOnlineByPing), and Java isReachable no longer
%   %   % decides (VDCore W068)
%
% 2026_12_03b by Sean Brennan, sbrennan@psu.edu (drafted with Claude)
% - In fcn_DebugTools_autoInstallRepos
%   % * BUG FIX: the newest installed DebugTools was picked by
%   %   % alphabetical order, so an old DebugTools_v2023_... folder beat
%   %   % DebugTools_2026_...; now picked by the date in the name (new
%   %   % fcn_INTERNAL_findNewestReleaseFolder)
%   % * BUG FIX: GitHub was asked for DebugTools' newest release twice per
%   %   % run, using two of its 60 hourly requests; now once
%   % * BUG FIX: removing old releases searched "<shortName>*", which
%   %   % could match (and delete) another library starting with the same
%   %   % letters, and "Utilities\*" (every library) for a release name
%   %   % with no underscore; now "<shortName>_*", folders only, and
%   %   % nothing when there is no short name
%   % * BUG FIX: the search for a prior DebugTools install used
%   %   % 'DebugTools*.', which likely matches nothing on Mac and Linux
%   % * BUG FIX: run inside the DebugTools repo, it made an Installer
%   %   % folder there, though its comment said it would not (W008)
%   % * dependency_name(1:10) replaced by startsWith, which also works for
%   %   % names shorter than 10 characters
%   % * NEW: hand-off. thisInstallerRelease names the release this code
%   %   % belongs to (EDIT HERE before each release). If a NEWER
%   %   % DebugTools is installed during the run, this installer hands
%   %   % the rest of the job to that newer installer at once, so its
%   %   % fixes work on the first run, not the next one. Guarded against
%   %   % loops (global FLAG_DEBUGTOOLS_AUTOINSTALL_HANDOFF_RUNNING, only
%   %   % to a strictly newer release, never inside DebugTools)
%   % * BUG FIX (B001): the internal online check gave weboptions its
%   %   % timeout in milliseconds, read as seconds, so an offline check
%   %   % hung; now timeout/1000 (same fix as isThisComputerOnline)
%   % * BUG FIX (B002): its web checks ask for a new connection each
%   %   % time ("Connection: close"); a reused connection made the first
%   %   % check after the network dropped wait ~20 s
%
% 2026_12_03c by Sean Brennan, sbrennan@psu.edu (drafted with Claude)
% - In fcn_DebugTools_autoInstallRepos
%   % * W005: the newest release of each repo is read from the redirect
%   %   % of github.com/<owner>/<repo>/releases/latest (a web page, not
%   %   % the API), so a normal install uses none of the API's 60
%   %   % requests per hour per network address; the API is asked only
%   %   % if the page gives no tag (new fcn_INTERNAL_tagFromReleasesPage,
%   %   % a copy of the one in fcn_DebugTools_findLatestGitHubRelease)
%
% 2026_12_04 by Sean Brennan, sbrennan@psu.edu (drafted with Claude)
% - In fcn_DebugTools_autoInstallRepos
%   % * W010: before contacting GitHub, asks how many API requests are
%   %   % left (free; INTERNAL copy of fcn_DebugTools_queryGitHubRateLimit).
%   %   % Under rateLimitThreshold (EDIT HERE, 20): GitHub is not contacted;
%   %   % installed libraries are used, with a message saying what
%   %   % happened, when to come back, and that it is not the user's
%   %   % fault; with nothing installed, it stops with that message. The
%   %   % environment variable MATLABFLAG_DEBUGTOOLS_FORCE_GITHUB_UNDER_LIMIT
%   %   % forces one run (cleared when read). Count unknown: continues.
%   % * W010: each installed library folder gets installedFrom.txt (its
%   %   % repo URL), also added to older installs at the next online run
%   % * BUG FIX (B003): offline, every library after DebugTools still
%   %   % asked GitHub for its release, so the install stopped; now the
%   %   % newest installed release is found by installedFrom.txt
%
% 2026_12_04b by Sean Brennan, sbrennan@psu.edu (drafted with Claude)
% - In fcn_INTERNAL_clearUtilitiesFromPathAndFolders
%   % * BUG FIX (Mac and Linux, W011, from VDCore): the path was split on
%   %   % ';' only, so nothing was removed there; now pathsep
%   % * thisInstallerRelease set to DebugTools_2026_12_04b for the release
%
% 2026_12_04 by Sean Brennan, sbrennan@psu.edu (drafted with Claude; for
% the release after DebugTools_2026_12_04b)
% - In fcn_DebugTools_autoInstallRepos
%   % * W012 (D027, D031): the list of repos grows as it is installed: each
%   %   % installed repo's dependencies.json is read (INTERNAL copy of
%   %   % fcn_DebugTools_readDependencyList) and the repos it names are
%   %   % added, each printed with "(needed by ...)". A repo is never added
%   %   % twice (cycles, shared libraries), nor the repo being set up (read
%   %   % from its .git/config); a chain deeper than maxDependencyDepth
%   %   % (EDIT HERE, 10) stops with the chain printed
%   % * Offline or near GitHub's limit (D030, Q044: A): the whole list is
%   %   % checked first; if libraries are missing, one error names all of
%   %   % them and who needs each, says nothing was added to the path, and
%   %   % gives both ways out (connect, or copy a Utilities folder)
%   % * thisInstallerRelease set to DebugTools_2026_12_05 for the release
%
% 2026_12_06 by Sean Brennan, sbrennan@psu.edu (drafted with Claude)
% - In fcn_DebugTools_autoInstallRepos
%   % * W017: INTERNAL copy of fcn_DebugTools_readDependencyList updated:
%   %   % an empty file lists nothing; a byte-order mark is skipped;
%   %   % Subfolders must be plain folder names; one Name given to two
%   %   % different repos stops, naming both
%   % * W017: a library listed from outside github.com/ivsg-psu is
%   %   % installed with a "use it with caution" note
%   % * W017 (D043): with MATLABFLAG_DEBUGTOOLS_FLAG_DO_DEBUG = 1, a library
%   %   % with no dependencies.json is named (for the maintainer only)
%   % * W017: when GitHub gives no release for a repo, the error names it,
%   %   % who needs it, and the likely causes (misspelled, no release yet,
%   %   % or private: IVSG libraries must be public repos)
%   % * thisInstallerRelease set to DebugTools_2026_12_06 for the release
%
% 2026_12_07 by Sean Brennan, sbrennan@psu.edu (drafted with Claude)
% - In fcn_DebugTools_autoInstallRepos
%   % * thisInstallerRelease set to DebugTools_2026_12_07 for the release
%   %   % (no other change to the installer in this release)
%
% 2026_12_07 by Sean Brennan, sbrennan@psu.edu (drafted with Claude)
% - In fcn_DebugTools_autoInstallRepos
%   % * thisInstallerRelease set to DebugTools_2026_12_07b for the release
%   %   % (no other change to the installer in this release; its zip no
%   %   % longer carries Claude's working files, W021)
%
% 2026_12_08 by Sean Brennan, sbrennan@psu.edu (drafted with Claude)
% - In fcn_DebugTools_autoInstallRepos
%   % * thisInstallerRelease set to DebugTools_2026_12_08 for the release
%   %   % (no other change to the installer in this release)
%
% 2026_12_08 by Sean Brennan, sbrennan@psu.edu (drafted with Claude)
% - In fcn_DebugTools_autoInstallRepos (W027 a)
%   % * Four internal functions now close with the template's comment,
%   %   % "end % Ends fcn_INTERNAL_<name>": installDependencies,
%   %   % isThisComputerOnline, findLatestGitHubRelease,
%   %   % addSubdirectoriesToPath. Comments only; no change to the code.
%   % * thisInstallerRelease set to DebugTools_2026_12_08b for the release
%
% 2026_12_08 by Sean Brennan, sbrennan@psu.edu (drafted with Claude)
% - In fcn_DebugTools_autoInstallRepos
%   % * thisInstallerRelease set to DebugTools_2026_12_08c for the release
%   %   % of W026 C and W044 (checkInputsToFunctions). No other change
%
% 2026_12_08 by Sean Brennan, sbrennan@psu.edu (drafted with Claude)
% - In fcn_DebugTools_autoInstallRepos (W042)
%   % * Header: the title line names the file exactly (it was in capital
%   %   % letters), and the "IVSG template: function v1.0" line is added.
%   %   % No change to the code
%
% 2026_12_09 by Sean Brennan, sbrennan@psu.edu (drafted with Claude)
% - In fcn_DebugTools_autoInstallRepos
%   % * thisInstallerRelease set to DebugTools_2026_12_09 for the release
%   %   % of B020, W042 and W043. No other change
%
% 2026_12_10 by Sean Brennan, sbrennan@psu.edu (drafted with Claude)
% - In fcn_DebugTools_autoInstallRepos
%   % * thisInstallerRelease set to DebugTools_2026_12_11 for the release
%   %   % of W048 (first set to 2026_12_10; the release was made after
%   %   % midnight, so it carries the next day's date, Q124). No other change
%
% 2026_12_11 by Sean Brennan, sbrennan@psu.edu (drafted with Claude)
% - In fcn_DebugTools_autoInstallRepos (W039, Q128)
%   % * Three line-level %#ok<NASGU> pragmas taken out of the INTERNAL copy
%   %   % of isThisComputerOnline: the file-wide %#ok<*NASGU> already
%   %   % covers them, and Code Analyzer reported them as no longer needed.
%   %   % No change to the code
%
% 2026_12_12 by Sean Brennan, sbrennan@psu.edu (drafted with Claude)
% - In fcn_DebugTools_autoInstallRepos (W051)
%   % * thisInstallerRelease set to DebugTools_2026_12_12, the release of
%   %   % W051, W045 and W039. No other change
%   % * thisInstallerRelease set to DebugTools_2026_12_12b for the release
%   %   % of W054 (a document taken out of the repo). No other change
%
% 2026_12_14 by Sean Brennan, sbrennan@psu.edu (drafted with Claude)
% - In fcn_DebugTools_autoInstallRepos (W061, VertexSkeleton request W027)
%   % * The global flag's name, built from the repo's folder name, is made
%   %   % a valid MATLAB name with matlab.lang.makeValidName. A folder
%   %   % name with hyphens (a fresh "git clone" of an IVSG repo) stopped
%   %   % the installer with "Invalid use of operator"
%   % * The same change in the INTERNAL copy of installDependencies
%   % * thisInstallerRelease set to DebugTools_2026_12_14 for the release
%   %   % of W061 and W060
%
% 2026_12_22 by Sean Brennan, sbrennan@psu.edu (drafted with Claude)
% - In fcn_DebugTools_autoInstallRepos
%   % * thisInstallerRelease set to DebugTools_2026_12_22 for the release
%   %   % of W058, W067, W068 and W069. No other change
%
% 2026_12_23 by Sean Brennan, sbrennan@psu.edu (drafted with Claude)
% - In fcn_DebugTools_autoInstallRepos (W063)
%   % * Fixed bug (B022): in one MATLAB, a second repo that needed a library
%   %   % release the first repo had just installed stopped with "Unable to
%   %   % add directory". The inner install step no longer trusts its
%   %   % global flag, which any repo may have set
%   % * The "already installed" quick exit and its global flag, named after
%   %   % the repo's folder, are gone: nothing ever set the flag. What is
%   %   % installed is read from the Utilities folder each time
%   % * flagForceInstalls did nothing but clear that flag. It is still
%   %   % accepted, and the header says it is no longer used
%   % * thisInstallerRelease set to DebugTools_2026_12_23 for the release
%   %   % of W063, W056 and W069
%   % * thisInstallerRelease set to DebugTools_2026_12_23b for the release
%   %   % of W073, W074 and W075. No other change
%   % * thisInstallerRelease set to DebugTools_2026_12_23c for the release
%   %   % of W055. No other change
%
% 2026_12_24 by Sean Brennan, sbrennan@psu.edu (drafted with Claude)
% - In fcn_DebugTools_autoInstallRepos
%   % * thisInstallerRelease set to DebugTools_2026_12_24 for the release
%   %   % of W076. No other change

% TO-DO:
% - (Done in W012, 2026_12_04: the libraries each dependency needs are
%   added to the list, and the repo being set up is never installed into
%   its own Utilities folder.)

%% Debugging and Input checks

% Check if flag_max_speed set. This occurs if the figNum variable input
% argument (varargin) is given a number of -1, which is not a valid figure
% number.
MAX_NARGIN = 4; % The largest Number of argument inputs to the function
flag_max_speed = 0;
if (nargin==MAX_NARGIN && isequal(varargin{end},-1))
	flag_do_debug = 0; %     % Flag to plot the results for debugging
	flag_check_inputs = 0; % Flag to perform input checking
	flag_max_speed = 1;
else
	% Check to see if we are externally setting debug mode to be "on"
	flag_do_debug = 0; %     % Flag to plot the results for debugging
	flag_check_inputs = 1; % Flag to perform input checking
	MATLABFLAG_DEBUGTOOLS_FLAG_CHECK_INPUTS = getenv("MATLABFLAG_DEBUGTOOLS_FLAG_CHECK_INPUTS");
	MATLABFLAG_DEBUGTOOLS_FLAG_DO_DEBUG = getenv("MATLABFLAG_DEBUGTOOLS_FLAG_DO_DEBUG");
	if ~isempty(MATLABFLAG_DEBUGTOOLS_FLAG_CHECK_INPUTS) && ~isempty(MATLABFLAG_DEBUGTOOLS_FLAG_DO_DEBUG)
		flag_do_debug = str2double(MATLABFLAG_DEBUGTOOLS_FLAG_DO_DEBUG);
		flag_check_inputs  = str2double(MATLABFLAG_DEBUGTOOLS_FLAG_CHECK_INPUTS);
	end
end

% flag_do_debug = 1;

if flag_do_debug
	st = dbstack; %#ok<*UNRCH>
	fprintf(1,'STARTING function: %s, in file: %s\n',st(1).name,st(1).file);
	debug_figNum = 999978;
else
	debug_figNum = [];
end
%% check input arguments
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
%   _____                   _
%  |_   _|                 | |
%    | |  _ __  _ __  _   _| |_ ___
%    | | | '_ \| '_ \| | | | __/ __|
%   _| |_| | | | |_) | |_| | |_\__ \
%  |_____|_| |_| .__/ \__,_|\__|___/
%              | |
%              |_|
% See: http://patorjk.com/software/taag/#p=display&f=Big&t=Inputs
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%

if 0 == flag_max_speed
	if flag_check_inputs == 1
		% Are there the right number of inputs?
		narginchk(2,MAX_NARGIN);

		% Check the dependencyURLs to be sure it is a text style or cell
		% string
		if ~iscell(dependencyURLs)
			if ~ischar(dependencyURLs) && ~isstring(dependencyURLs)
				warning('backtrace','on');
				warning('Unrecognized type for input argument dependencyURLs. Must exit.');
				error('Unable to recognize dependencyURLs input. Expecting a character or string, but type was neither. Exiting');
			end
		end

		% Check the dependencySubfolders to be sure it is empty or cell
		if ~iscell(dependencySubfolders)
			if ~isempty(dependencySubfolders)
				warning('backtrace','on');
				warning('Unrecognized type for input argument dependencySubfolders. Must exit.');
				error('Unable to recognize dependency subfolder input. Exiting');
			end

		end

	end
end

% (The 3rd input, flagForceInstalls, is accepted but no longer used; see
% the header, W063.)

% Check to see if user specifies figNum?
flag_do_plots = 0; % Default is to NOT show plots
if (0==flag_max_speed) && (MAX_NARGIN == nargin)
	temp = varargin{end};
	if ~isempty(temp)
		figNum = temp;
		flag_do_plots = 1;
	end
end

%% Start of main code
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
%   __  __       _
%  |  \/  |     (_)
%  | \  / | __ _ _ _ __
%  | |\/| |/ _` | | '_ \
%  | |  | | (_| | | | | |
%  |_|  |_|\__,_|_|_| |_|
%
%See: http://patorjk.com/software/taag/#p=display&f=Big&t=Main
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%§

% What is already installed is decided by looking in this repo's own
% Utilities folder, every time, never by a flag kept in memory: a flag
% outlives a switch to another repo in the same MATLAB (W063, B022).

% If user gives a string URL input, convert into cell array for consistency
if ~iscell(dependencyURLs)
	dependencyURLs = {dependencyURLs};
end


% Make a list of all repos that are requested to be installed. Make sure
% DebugTools is the first one.
[orderedListOfRequestedInstalls, orderedListOfSubfolders] = ...
	fcn_INTERNAL_confirmDebugToolsIsFirstOnInstallList(dependencyURLs, dependencySubfolders);

% Save the root directory, so we can get back to it after some of the
% operations below. We use the Print Working Directory command (pwd) to
% do this. Note: this command is from Unix/Linux world, but is so
% useful that MATLAB made their own!
root_directory_name = pwd;

% Is this function running inside the DebugTools repo itself? There, the
% file in Functions is the source of this installer, and no Installer
% folder copy should be made (see the copy step near the end)
flag_runningInsideDebugTools = 2==exist(fullfile(root_directory_name,'Functions','fcn_DebugTools_autoInstallRepos.m'),'file');

% EDIT HERE, before every DebugTools release: the release this installer
% code belongs to (the GitHub tag the release will get). It lets an old
% copy of this installer (for example, a repo's Installer folder) see that
% a NEWER DebugTools has been installed, and hand the rest of the work to
% that newer installer in the same run (see "Hand off" below).
thisInstallerRelease = 'DebugTools_2026_12_24';

% EDIT HERE: when GitHub says fewer than this many API requests are left
% this hour (for this network address, shared by everyone on it), the
% installer does not contact GitHub at all and uses the libraries already
% installed (W010, D024). This keeps a reserve, so a fix can still be
% downloaded after something on the network has used up most of them.
rateLimitThreshold = 20;

%% Check to see if DebugTools is available
% This section checks to see if DebugTools is installed and, if there's
% internet, whether the installation is the latest version. There's 4
% possible results:
%
% * CASE 1: There's no internet and it is not previously installed - throw
% an error because there's nothing we can do
%
% * CASE 2: There's no internet and it was previously installed - use the
% old version and warn the user
%
% * CASE 3: There's internet and it is not previously installed - must
% install
%
% * CASE 4: There's internet and it was previously installed - check the
% old version and compare to the new, and only update if they are different
%

latestDebugReleaseName = [];
% Check if previous DebugTool installs exist?
flag_previousDebugFound = fcn_INTERNAL_checkForPriorDebugInstall;

% Check if online using internal tool
flag_isOnline = fcn_INTERNAL_isThisComputerOnline;

% W010: when online, first ask GitHub how many requests are left (asking
% is free). Too few: treat this run like an offline one, using only what
% is already installed, and say so. Offline: the same, without asking.
rateLimitMessage = '';
if flag_isOnline
	[flag_useInstalledOnly, rateLimitMessage] = fcn_INTERNAL_checkRateLimitGuard(rateLimitThreshold);
else
	flag_useInstalledOnly = true;
end

% Eliminate the bad case first - the computer is offline (or must not
% contact GitHub) and no previous install found
flag_debugInstallNeeded = []; % Set equal to blank to create a fail case
if flag_useInstalledOnly
	% We are offline, or near GitHub's limit
	if ~flag_previousDebugFound
		% This is CASE1
		if isempty(rateLimitMessage)
			error('An install is needed of DebugTools, but the computer is offline and no previous installations could be found. Must exit.')
		else
			error('%s\nDebugTools is not installed yet, so there is nothing to fall back on. Please run this again after the time above.\n%s', ...
				rateLimitMessage, fcn_INTERNAL_forceHelpText);
		end

	else
		% This is CASE2
		% If a prior debug was found, get that release name and use it as
		% standby
		% Only enter here if we found a prior release and we are not
		% online. Assume using latest release if prior install, but warn user
		saved = warning("query","backtrace");
		warning("off","backtrace");
		if ~flag_isOnline
			warning('Computer is offline, but prior version of DebugTools was found. Using this prior version');
		else
			warning('%s\nUsing the libraries already installed in the Utilities folder.', rateLimitMessage);
		end
		warning(saved);
		flag_debugInstallNeeded = false;

		% Pick the newest installed release by the date in its name (not
		% by alphabetical order, which can pick an old release)
		latestDebugReleaseName = fcn_INTERNAL_findNewestReleaseFolder(fullfile(pwd,'Utilities'),'DebugTools');
	end
else
	% We we are online, so check latest release... Pull out owner and repoName of DebugTools
	[owner, repoName] = fcn_INTERNAL_extractOwnerAndRepoFromURL('https://github.com/ivsg-psu/Errata_Tutorials_DebugTools');
	latestReleaseStruct = fcn_INTERNAL_findLatestGitHubRelease(owner, repoName, (-1));
	latestDebugReleaseName      = latestReleaseStruct.tag_name;

	if ~flag_previousDebugFound
		% CASE 3: No previous version were found, so we MUST install
		flag_debugInstallNeeded = true;
	else

		% * CASE 4: There's internet and it was previously installed - check the
		% old version and compare to the new, and only update if they are different
		
		% Check if this exact release already exists in Utilities
		searchString = fullfile(pwd,'Utilities'); %,latestDebugReleaseName);
		tempPath = dir(searchString);
		% Is there anything inside the Utilities folder?
		if isempty(tempPath)
			% Nothing is there
			flag_debugInstallNeeded = true;
		else
			% Check if any names match the most recent DebugTools version
			installedNames = {tempPath.name}';
			matches = strcmp(installedNames,latestDebugReleaseName);
			if ~any(matches)
				% The online version does NOT match the one installed, so need
				% to install
				flag_debugInstallNeeded = true;
			else
				% The exact same version was found. No install needed!
				flag_debugInstallNeeded = false;
			end
		end
	end
end

% At this point, we should know if we need to do an install
% Check fail case
if isempty(flag_debugInstallNeeded)
	error('An unexpected fail case occurred in AutoInstall of DebugTools. Exiting!');
end

flag_debugToolsWasInstalled = false;
if flag_debugInstallNeeded
	% Check fail case
	if isempty(latestDebugReleaseName)
		error('Unable to find any DebugTools releases to add to path. Must exit!');
	end
	if flag_isOnline
		fprintf(1,'\tAdding library: %s ...',latestDebugReleaseName);

		% Install DebugTools using internal function and trusted repo
		dependency_name      = latestDebugReleaseName;
		dependency_subfolders = {'Functions','Data'};
		dependency_url        = cat(2,'https://github.com/ivsg-psu/Errata_Tutorials_DebugTools/archive/refs/tags/',...
			latestDebugReleaseName,'.zip');
		% The last input, 1, says to install whatever the global flag of an
		% earlier install in this MATLAB says: the folder was looked for
		% above and is not in this repo (B022)
		fcn_INTERNAL_installDependencies(latestDebugReleaseName, dependency_subfolders, dependency_url, 1);

		% Make sure it worked
		expectedDirectory = fullfile(pwd,'Utilities',dependency_name);
		if ~exist(expectedDirectory,'dir')
			warning('backtrace','on');
			warning('Attempted install but expected directory was not created.');
			error('Unable to add directory: %s Must quit!\n',expectedDirectory);
		else
			fprintf(1,'Done.\n');
		end


		flag_debugToolsWasInstalled = true;
	else
		% Add latest release to the path
		debugDirectory = fullfile(pwd,'Utilities',latestDebugReleaseName);
		fcn_INTERNAL_addSubdirectoriesToPath(debugDirectory,{'Functions','Data'});

	end %
elseif ~flag_useInstalledOnly
	% (When using installed libraries only, the loop below prints this)
	fprintf(1,'\tUsing previously installed library: %s\n',latestDebugReleaseName);
end

%% Hand off to a newer installer, if one is now installed
% If the DebugTools release now in Utilities is NEWER than this installer
% code (thisInstallerRelease), the newer installer finishes the job, in
% this same run, so its fixes are used at once instead of on the next run.
% Guards against handing off in a loop:
%  * only to a strictly newer release;
%  * never while a hand-off is already running (the global flag below;
%    the newer installer sees it and does the work itself);
%  * never inside the DebugTools repo, where this file is the code being
%    worked on;
%  * only if the function found really is the installed copy.
% A global on purpose: it must reach the OTHER copy of this installer,
% and old releases cannot take a new input for it
global FLAG_DEBUGTOOLS_AUTOINSTALL_HANDOFF_RUNNING %#ok<GVMIS>
if ~flag_runningInsideDebugTools ...
		&& isempty(FLAG_DEBUGTOOLS_AUTOINSTALL_HANDOFF_RUNNING) ...
		&& fcn_INTERNAL_isReleaseNewer(latestDebugReleaseName, thisInstallerRelease)

	newerInstallerFolder = fullfile(root_directory_name,'Utilities',latestDebugReleaseName,'Functions');
	newerInstallerFile   = fullfile(newerInstallerFolder,'fcn_DebugTools_autoInstallRepos.m');
	if 2==exist(newerInstallerFile,'file')
		% Make a function handle to the installed copy: inside its folder,
		% that copy is the one MATLAB finds
		cd(newerInstallerFolder);
		handleNewerInstaller = @fcn_DebugTools_autoInstallRepos;
		cd(root_directory_name);
		handleInfo = functions(handleNewerInstaller);

		if strcmpi(handleInfo.file, newerInstallerFile)
			% This installer just installed the newer DebugTools, so it
			% refreshes the repo's Installer copy now: the newer installer
			% will find DebugTools already installed and would skip it
			if flag_debugToolsWasInstalled
				fcn_INTERNAL_copyInstallerIntoRepo(root_directory_name, ...
					fullfile(root_directory_name,'Utilities',latestDebugReleaseName));
			end
			fprintf(1,'\tHanding off to the newer installer in %s (this installer is from %s)\n', ...
				latestDebugReleaseName, thisInstallerRelease);
			FLAG_DEBUGTOOLS_AUTOINSTALL_HANDOFF_RUNNING = 1;
			% Clear the flag again however the newer installer ends
			% (even with an error)
			handOffCleanup = onCleanup(@fcn_INTERNAL_clearHandOffFlag);
			handleNewerInstaller(dependencyURLs, dependencySubfolders, varargin{:});
			clear handOffCleanup
			return
		else
			warning('backtrace','off');
			warning('Did not hand off to the newer installer %s: MATLAB found %s instead. Continuing with this installer.', ...
				newerInstallerFile, handleInfo.file);
			warning('backtrace','on');
		end
	end
end

%% Other folders
% The list of repos to install grows as it is worked through (W012, D027):
% after each repo is installed (or found installed), its dependencies.json
% is read, and every repo it names that is not on the list yet is added to
% the end. So a library brings the libraries it needs, and they bring
% theirs. Releases made before W012 have no such file and add nothing.
% Guards: a repo already on the list is never added again (this stops
% cycles, A needs B needs A, and installs a shared library once), and a
% chain deeper than maxDependencyDepth stops with the chain printed, so a
% wrong file cannot run on forever.

% EDIT HERE: how deep a chain of libraries needing libraries may go
maxDependencyDepth = 10;

parentOfRepo = zeros(length(orderedListOfRequestedInstalls),1); % 0: asked for by this repo itself
depthOfRepo  = ones(length(orderedListOfRequestedInstalls),1);
visitedRepoKeys = cellfun(@fcn_INTERNAL_normalizeRepoURL, orderedListOfRequestedInstalls, 'UniformOutput', false);
% This repo itself is never installed into its own Utilities folder, even
% if a library lists it (its address is read from git, when it has one)
thisRepoURL = fcn_INTERNAL_findThisRepoURL(root_directory_name);
if ~isempty(thisRepoURL)
	visitedRepoKeys{end+1,1} = fcn_INTERNAL_normalizeRepoURL(thisRepoURL);
end

% Offline, or near GitHub's limit (W010): do not contact GitHub; use the
% newest installed release of each repo, found by the installedFrom.txt
% file each install leaves in its folder (B003). Nothing is removed or
% downloaded. The whole list is checked first (D030, Q044: A): if any
% library is missing, one error names all of them and who needs each, and
% nothing is added to the path.
if flag_useInstalledOnly
	installedNames = {};
	missingText = {};
	ith_repo = 0;
	while ith_repo < length(orderedListOfRequestedInstalls)
		ith_repo = ith_repo + 1;
		thisURL = orderedListOfRequestedInstalls{ith_repo};
		if ith_repo==1
			dependency_name = latestDebugReleaseName; % DebugTools, found above
		else
			dependency_name = fcn_INTERNAL_findInstalledReleaseByMarker(fullfile(pwd,'Utilities'), thisURL);
		end
		installedNames{ith_repo,1} = dependency_name; %#ok<AGROW>
		if isempty(dependency_name)
			% Not installed: its own list cannot be read either
			missingText{end+1,1} = sprintf('    %s%s', thisURL, fcn_INTERNAL_neededByText(orderedListOfRequestedInstalls, parentOfRepo, ith_repo)); %#ok<AGROW>
			continue
		end
		[orderedListOfRequestedInstalls, orderedListOfSubfolders, parentOfRepo, depthOfRepo, visitedRepoKeys] = ...
			fcn_INTERNAL_addListedDependencies(fullfile(pwd,'Utilities',dependency_name), ith_repo, ...
			orderedListOfRequestedInstalls, orderedListOfSubfolders, parentOfRepo, depthOfRepo, visitedRepoKeys, maxDependencyDepth);
	end

	if ~isempty(missingText)
		missingMessage = sprintf(['%d of the libraries this repo needs are not installed in the Utilities folder, ' ...
			'and they cannot be downloaded now:\n%s\nNothing was added to the path. Two ways to fix this:\n' ...
			'  1. Connect to the internet and run this again.\n' ...
			'  2. Copy the whole Utilities folder from a computer that has already run this repo''s demo into %s, ' ...
			'then run this again (installed copies are recognized by the installedFrom.txt file in each).'], ...
			length(missingText), strjoin(missingText', newline), root_directory_name);
		if isempty(rateLimitMessage)
			error('fcn_DebugTools_autoInstallRepos:missingOffline', 'The computer is offline. %s', missingMessage);
		else
			error('fcn_DebugTools_autoInstallRepos:missingOffline', '%s\n%s\n%s', ...
				rateLimitMessage, missingMessage, fcn_INTERNAL_forceHelpText);
		end
	end

	for ith_repo = 1:length(installedNames)
		fprintf(1,'\tUsing previously installed library: %s (GitHub not contacted)%s\n', installedNames{ith_repo}, ...
			fcn_INTERNAL_neededByText(orderedListOfRequestedInstalls, parentOfRepo, ith_repo));
		fcn_INTERNAL_addSubdirectoriesToPath(fullfile(pwd,'Utilities',installedNames{ith_repo}), orderedListOfSubfolders{ith_repo,1});
	end
end

% Online: install each repo on the list, newest release
ith_repo = 0;
while ~flag_useInstalledOnly && ith_repo < length(orderedListOfRequestedInstalls)
	ith_repo = ith_repo + 1;

	thisURL = orderedListOfRequestedInstalls{ith_repo};

	% Pull out owner and repoName
	[owner, repoName] = fcn_INTERNAL_extractOwnerAndRepoFromURL(thisURL);
	if parentOfRepo(ith_repo) > 0
		fprintf(1,'\tLibrary %s is added to the list%s\n', repoName, ...
			fcn_INTERNAL_neededByText(orderedListOfRequestedInstalls, parentOfRepo, ith_repo));
	end

	% Check latest release
	if ith_repo==1 && ~isempty(latestDebugReleaseName)
		% DebugTools is always first on this list, and its release was
		% already found above. Asking GitHub again would use up another of
		% its limited hourly requests (60 per hour per network address)
		dependency_name = latestDebugReleaseName;
	else
		try
			latestReleaseStruct = fcn_INTERNAL_findLatestGitHubRelease(owner, repoName, (-1));
		catch ME
			% W017 (case C12): say which repo, who needs it, and the
			% likely causes, including IVSG's rule that every library
			% must be a public repo (a private one looks missing)
			error('fcn_DebugTools_autoInstallRepos:repoNotFound', '%s', ...
				fcn_INTERNAL_repoNotFoundText(thisURL, ...
				fcn_INTERNAL_neededByText(orderedListOfRequestedInstalls, parentOfRepo, ith_repo), ME.message));
		end
		dependency_name     = latestReleaseStruct.tag_name;
	end
	dependency_subfolders = orderedListOfSubfolders{ith_repo,1};
	dependency_url        = cat(2,'https://github.com/',...
		owner,'/',...
		repoName,'/archive/refs/tags/',...
		dependency_name,'.zip');

	% Check if prior releases exist in Utilities
	% Only folders named <shortName>_..., so that, for example, a search
	% for "Path" releases cannot match (and delete) "PathClass_..."
	% folders. A release name with no underscore gives no short name, and
	% then nothing is removed (before, the search became "Utilities\*",
	% which would have removed every other installed library)
	shortDependencyName = extractBefore(dependency_name,'_');
	if isempty(shortDependencyName) || ismissing(string(shortDependencyName))
		tempPath = struct('name',{}); % an empty list: nothing to remove
	else
		searchString = fullfile(pwd,'Utilities',cat(2,char(shortDependencyName),'_*'));
		tempPath = dir(searchString);
		tempPath = tempPath([tempPath.isdir]);
	end
	flagsReposToRemove = ~strcmp({tempPath.name},dependency_name);
	thisFolder = fullfile(pwd,'Utilities');
	for ith_flag = 1:length(flagsReposToRemove)
		if flagsReposToRemove(ith_flag)
			thisDirectory = tempPath(ith_flag).name;
			fprintf(1,'\tRemoving deprecated library: %s ...',thisDirectory);
			directoryPath = fullfile(thisFolder, thisDirectory);

			% Remove the folder from the path
			% Clear out any path directories under Utilities
			path_dirs = regexp(path,pathsep,'split');
			for ith_dir = 1:length(path_dirs)
				utility_flag = strfind(path_dirs{ith_dir},directoryPath);
				if ~isempty(utility_flag)
					rmpath(path_dirs{ith_dir});
				end
			end

			% Erase the folder
			[status,message,message_ID] = rmdir(directoryPath,'s');
			if 0==status
				warning('backtrace','on');
				warning('Attempted to remove a directory but encountered error.');
				error('Unable remove directory: %s \nReason message: %s \nand message_ID: %s\n',directoryPath, message,message_ID);
			else
				fprintf(1,'Done.\n');
			end
		end
	end

	% Perform install of latest version
	expectedDirectory = fullfile(pwd,'Utilities',dependency_name);

	% If the directory does not exist, or if this is DebugTools, need to
	% install or link.
	if ~exist(expectedDirectory,'dir') 
		fprintf(1,'\tAdding library: %s ...',dependency_name);
		fcn_INTERNAL_installDependencies(dependency_name, dependency_subfolders, dependency_url, 1); % 1: see B022 above

		% Make sure it worked
		if ~exist(expectedDirectory,'dir')
			warning('backtrace','on');
			warning('Attempted install but expected directory was not created.');
			error('Unable to add directory: %s Must quit!\n',expectedDirectory);
		else
			fprintf(1,'Done.\n');
		end
	else
		fprintf(1,'\tSkipping already installed library: %s\n',dependency_name);
		fcn_INTERNAL_addSubdirectoriesToPath(expectedDirectory,dependency_subfolders);
	end

	% Record which repo this folder came from, so a later offline run can
	% find it (W010). Also added to folders installed before this existed.
	fcn_INTERNAL_writeInstallMarker(expectedDirectory, thisURL);

	% Add the repos this one needs, from its dependencies.json (W012)
	[orderedListOfRequestedInstalls, orderedListOfSubfolders, parentOfRepo, depthOfRepo, visitedRepoKeys] = ...
		fcn_INTERNAL_addListedDependencies(expectedDirectory, ith_repo, ...
		orderedListOfRequestedInstalls, orderedListOfSubfolders, parentOfRepo, depthOfRepo, visitedRepoKeys, maxDependencyDepth);

	% If Debug install, copy this file into Installer folder UNLESS debugging within
	% DebugTools (as this overwrites the changes!!)
	if ith_repo==1 && flag_debugToolsWasInstalled && ~flag_runningInsideDebugTools
		fcn_INTERNAL_copyInstallerIntoRepo(root_directory_name, expectedDirectory);
	end
end


%% Plot the results (for debugging)?
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
%   _____       _
%  |  __ \     | |
%  | |  | | ___| |__  _   _  __ _
%  | |  | |/ _ \ '_ \| | | |/ _` |
%  | |__| |  __/ |_) | |_| | (_| |
%  |_____/ \___|_.__/ \__,_|\__, |
%                            __/ |
%                           |___/
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%

if flag_do_plots
	% % Extract and display release information
	% disp(['Repository: ', owner, '/', repo]);
	% if isfield(latestReleaseStruct, 'tag_name')
	%     disp(['Latest release version: ', latestReleaseStruct.tag_name]);
	% else
	%     disp('Could not find tag_name in the release information.');
	% end
	%
	% if isfield(latestReleaseStruct, 'name')
	%     disp(['Release Name: ', latestReleaseStruct.name]);
	% end
	%
	% if isfield(latestReleaseStruct, 'published_at')
	%     disp(['Published At: ', latestReleaseStruct.published_at]);
	% end
	%
	% if isfield(latestReleaseStruct, 'body')
	%     disp('Release Notes:');
	%     disp(latestReleaseStruct.body);
	% end
end % Ends the flag_do_plot if statement

if flag_do_debug
	fprintf(1,'ENDING function: %s, in file: %s\n\n',st(1).name,st(1).file);
end


end % Ends the function

%% Functions follow
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
%   ______                _   _
%  |  ____|              | | (_)
%  | |__ _   _ _ __   ___| |_ _  ___  _ __  ___
%  |  __| | | | '_ \ / __| __| |/ _ \| '_ \/ __|
%  | |  | |_| | | | | (__| |_| | (_) | | | \__ \
%  |_|   \__,_|_| |_|\___|\__|_|\___/|_| |_|___/
%
% See: https://patorjk.com/software/taag/#p=display&f=Big&t=Functions
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%§


function fcn_INTERNAL_installDependencies(dependency_name, dependency_subfolders, dependency_url, varargin)
%% fcn_INTERNAL_installDependencies - MATLAB package installer from URL
%
% fcn_INTERNAL_installDependencies installs code packages that are
% specified by a URL pointing to a zip file into a default local subfolder,
% "Utilities", under the root folder. It also adds either the package
% subfoder or any specified sub-subfolders to the MATLAB path.
%
% If the Utilities folder does not exist, it is created.
%
% If the specified code package folder and all subfolders already exist,
% the package is not installed. Otherwise, the folders are created as
% needed, and the package is installed.
%
% If one does not wish to put these codes in different directories, the
% function can be easily modified with strings specifying the
% desired install location.
%
% For path creation, if the "DebugTools" package is being installed, the
% code installs the package, then shifts temporarily into the package to
% complete the path definitions for MATLAB. If the DebugTools is not
% already installed, an error is thrown as these tools are needed for the
% path creation.
%
% Finally, the code sets a global flag to indicate that the folders are
% initialized so that, in this session, if the code is called again the
% folders will not be installed. This global flag can be overwritten by an
% optional flag input.
%
% FORMAT:
%
%      fcn_INTERNAL_installDependencies(...
%           dependency_name, ...
%           dependency_subfolders, ...
%           dependency_url, (flag_force_creation))
%
% INPUTS:
%
%      dependency_name: the name given to the subfolder in the Utilities
%      directory for the package install
%
%      dependency_subfolders: in addition to the package subfoder, a list
%      of any specified sub-subfolders to the MATLAB path. Leave blank to
%      add only the package subfolder to the path. See the example below.
%
%      dependency_url: the URL pointing to the code package.
%
%      (OPTIONAL INPUTS)
%      flag_force_creation: if any value other than zero, forces the
%      install to occur even if the global flag is set.
%
% OUTPUTS:
%
%      (none)
%
% DEPENDENCIES:
%
%      This code will automatically get dependent files from the internet,
%      but of course this requires an internet connection. If the
%      DebugTools are being installed, it does not require any other
%      functions. But for other packages, it uses the following from the
%      DebugTools library: fcn_INTERNAL_addSubdirectoriesToPath
%
% EXAMPLES:
%
% % Define the name of subfolder to be created in "Utilities" subfolder
% dependency_name = 'DebugTools_v2023_01_18';
%
% % Define sub-subfolders that are in the code package that also need to be
% % added to the MATLAB path after install; the package install subfolder
% % is NOT added to path. OR: Leave empty ({}) to only add
% % the subfolder path without any sub-subfolder path additions.
% dependency_subfolders = {'Functions','Data'};
%
% % Define a universal resource locator (URL) pointing to the zip file to
% % install. For example, here is the zip file location to the Debugtools
% % package on GitHub:
% dependency_url = 'https://github.com/ivsg-psu/Errata_Tutorials_DebugTools/blob/main/Releases/DebugTools_v2023_01_18.zip?raw=true';
%
% % Call the function to do the install
% fcn_INTERNAL_installDependencies(dependency_name, dependency_subfolders, dependency_url)
%
%
% See also: script_test_fcn_DebugTools_autoInstallRepos
%
% This function was written on 2023_01_23 by S. Brennan
% Questions or comments? sbrennan@psu.edu

% REVISION HISTORY:
%
% 2025_11_11 by S. Brennan, sbrennan@psu.edu
% - wrote the code originally
%
% 2025_11_12 by S. Brennan, sbrennan@psu.edu
% - updated docstrings in header due to minor issues
% - updated header global flags
%
% 2025_11_20 by Sean Brennan, sbrennan@psu.edu
% - Formatted revision lists to Markdown format
% - cleaned up variable naming:
%   % * fig_+num to figNum

% TO-DO:
%
% 2025_11_20 by Sean Brennan, sbrennan@psu.edu
% - Add input argument checking

%% Debugging and Input checks

% Check if flag_max_speed set. This occurs if the figNum variable input
% argument (varargin) is given a number of -1, which is not a valid figure
% number.
MAX_NARGIN = 4; % The largest Number of argument inputs to the function
flag_max_speed = 0;
if (nargin==MAX_NARGIN && isequal(varargin{end},-1))
	flag_do_debug = 0; %     % Flag to plot the results for debugging
	flag_check_inputs = 0; % Flag to perform input checking
	flag_max_speed = 1;
else
	% Check to see if we are externally setting debug mode to be "on"
	flag_do_debug = 0; %     % Flag to plot the results for debugging
	flag_check_inputs = 1; % Flag to perform input checking
	MATLABFLAG_DEBUGTOOLS_FLAG_CHECK_INPUTS = getenv("MATLABFLAG_DEBUGTOOLS_FLAG_CHECK_INPUTS");
	MATLABFLAG_DEBUGTOOLS_FLAG_DO_DEBUG = getenv("MATLABFLAG_DEBUGTOOLS_FLAG_DO_DEBUG");
	if ~isempty(MATLABFLAG_DEBUGTOOLS_FLAG_CHECK_INPUTS) && ~isempty(MATLABFLAG_DEBUGTOOLS_FLAG_DO_DEBUG)
		flag_do_debug = str2double(MATLABFLAG_DEBUGTOOLS_FLAG_DO_DEBUG);
		flag_check_inputs  = str2double(MATLABFLAG_DEBUGTOOLS_FLAG_CHECK_INPUTS);
	end
end

% flag_do_debug = 1;

if flag_do_debug
	st = dbstack; %#ok<*UNRCH>
	fprintf(1,'STARTING function: %s, in file: %s\n',st(1).name,st(1).file);
	debug_figNum = 3443534;
else
	debug_figNum = [];
end
%% check input arguments
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
%   _____                   _
%  |_   _|                 | |
%    | |  _ __  _ __  _   _| |_ ___
%    | | | '_ \| '_ \| | | | __/ __|
%   _| |_| | | | |_) | |_| | |_\__ \
%  |_____|_| |_| .__/ \__,_|\__|___/
%              | |
%              |_|
% See: http://patorjk.com/software/taag/#p=display&f=Big&t=Inputs
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%

if 0 == flag_max_speed
	if flag_check_inputs == 1
		% Are there the right number of inputs?
		narginchk(3,MAX_NARGIN);

		% if nargin>=2
		%     % Check the variableTypeString input, make sure it is characters
		%     if ~ischar(variableTypeString)
		%         error('The variableTypeString input must be a character type, for example: ''Path'' ');
		%     end
		% end

	end
end

% Check to see if user specifies figNum?
flag_do_plots = 0; % Default is to NOT show plots
if (0==flag_max_speed) && (MAX_NARGIN == nargin)
	temp = varargin{end};
	if ~isempty(temp)
		figNum = temp;
		flag_do_plots = 1;
	end
end

% Setup figures if there is debugging
if flag_do_debug
	fig_debug = 2343432;
else
	fig_debug = []; %#ok<*NASGU>
end

%% Set the global variable - need this for input checking
% Create a variable name for our flag. Stylistically, global variables are
% usually all caps. makeValidName keeps the name valid whatever the
% release is called (W061).
flag_varname = matlab.lang.makeValidName(upper(cat(2,'flag_',dependency_name,'_Folders_Initialized')));

% Make the variable global
eval(sprintf('global %s',flag_varname));

if nargin==4
	if varargin{1}
		eval(sprintf('clear global %s',flag_varname));
	end
end


%% Main code starts here
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
%   __  __       _
%  |  \/  |     (_)
%  | \  / | __ _ _ _ __
%  | |\/| |/ _` | | '_ \
%  | |  | | (_| | | | | |
%  |_|  |_|\__,_|_|_| |_|
%
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%



if ~exist(flag_varname,'var') || isempty(eval(flag_varname))
	% Save the root directory, so we can get back to it after some of the
	% operations below. We use the Print Working Directory command (pwd) to
	% do this. Note: this command is from Unix/Linux world, but is so
	% useful that MATLAB made their own!
	root_directory_name = pwd;

	% Does the directory "Utilities" exist?
	utilities_folder_name = fullfile(root_directory_name,'Utilities');
	if ~exist(utilities_folder_name,'dir')
		% If we are in here, the directory does not exist. So create it
		% using mkdir
		[success_flag,error_message,message_ID] = mkdir(root_directory_name,'Utilities');

		% Did it work?
		if ~success_flag
			warning('backtrace','on');
			warning('Error encountered in creating Utilities directory.');
			error('Unable to make the Utilities directory. Reason: %s with message ID: %s\n',error_message,message_ID);
		elseif ~isempty(error_message)
			warning('backtrace','on');
			warning('The Utilities directory was created, but with a warning: %s\n and message ID: %s\n(continuing)\n',error_message, message_ID);
		end

	end

	% Does the directory for the dependency folder exist?
	dependency_folder_name = fullfile(root_directory_name,'Utilities',dependency_name);
	if ~exist(dependency_folder_name,'dir')
		% If we are in here, the directory does not exist. So create it
		% using mkdir
		[success_flag,error_message,message_ID] = mkdir(utilities_folder_name,dependency_name);

		% Did it work?
		if ~success_flag
			warning('backtrace','on');
			warning('Error encountered in creating dependency folder in Utilities directory.');
			error('Unable to make the dependency directory: %s. Reason: %s with message ID: %s\n',dependency_name, error_message,message_ID);
		elseif ~isempty(error_message)
			warning('backtrace','on');
			warning('The %s directory was created, but with a warning: %s\n and message ID: %s\n(continuing)\n',dependency_name, error_message, message_ID);
		end

	end

	% Do the subfolders exist?
	flag_allFoldersThere = 1;
	if isempty(dependency_subfolders{1})
		flag_allFoldersThere = 0;
	else
		for ith_folder = 1:length(dependency_subfolders)
			subfolder_name = dependency_subfolders{ith_folder};

			% Create the entire path
			subfunction_folder = fullfile(root_directory_name, 'Utilities', dependency_name,subfolder_name);

			% Check if the folder and file exists that is typically created when
			% unzipping.
			if ~exist(subfunction_folder,'dir')
				flag_allFoldersThere = 0;
			end
		end
	end

	% Do we need to unzip the files?
	if flag_allFoldersThere==0
		% Files do not exist yet - try unzipping them.
		save_file_name = tempname(root_directory_name);
		zip_file_name = websave(save_file_name,dependency_url);
		% CANT GET THIS TO WORK --> unzip(zip_file_url, debugTools_folder_name);

		% Is the file there?
		if ~exist(zip_file_name,'file')
			warning('backtrace','on');
			warning('Error encountered in downloading zip install.');
			error(['The zip file: %s for dependency: %s did not download correctly.\n' ...
				'This is usually because permissions are restricted on ' ...
				'the current directory. Check the code install ' ...
				'(see README.md) and try again.\n'],zip_file_name, dependency_name);
		end

		% Try unzipping
		unzip(zip_file_name, dependency_folder_name);

		% Did this work? If so, directory should not be empty
		directory_contents = dir(dependency_folder_name);
		if isempty(directory_contents)
			warning('backtrace','on');
			warning('Error encountered during unzip operation.');
			error(['The necessary dependency: %s has an error in install ' ...
				'where the zip file downloaded correctly, ' ...
				'but the unzip operation did not put any content ' ...
				'into the correct folder. ' ...
				'This suggests a bad zip file or permissions error ' ...
				'on the local computer.\n'],dependency_name);
		end

		% Check if is a nested install (for example, installing a folder
		% "Toolsets" under a folder called "Toolsets"). This can be found
		% if there's a folder whose name contains the dependency_name
		flag_is_nested_install = 0;
		for ith_entry = 1:length(directory_contents)
			if contains(directory_contents(ith_entry).name,dependency_name)
				if directory_contents(ith_entry).isdir
					flag_is_nested_install = 1;
					install_directory_from = fullfile(directory_contents(ith_entry).folder,directory_contents(ith_entry).name);
					if ispc
						install_files_from = fullfile(directory_contents(ith_entry).folder,directory_contents(ith_entry).name,'*.*'); % For PCs
					elseif ismac
						install_files_from = fullfile(directory_contents(ith_entry).folder,directory_contents(ith_entry).name,'*'); % For Macs
					elseif isunix
						install_files_from = fullfile(directory_contents(ith_entry).folder,directory_contents(ith_entry).name,'*'); % For Unix/Linux
					else
						error('Unrecognized OS encountered?!');
					end
					install_location_to = fullfile(directory_contents(ith_entry).folder);
				end
			end
		end

		if flag_is_nested_install
			[status,message,message_ID] = movefile(install_files_from,install_location_to);
			if 0==status
				warning('backtrace','on');
				warning('Error encountered in moving files during install.');
				error(['Unable to move files from directory: %s\n ' ...
					'To: %s \n' ...
					'Reason message: %s\n' ...
					'And message_ID: %s\n'],install_files_from,install_location_to, message,message_ID);
			end
			[status,message,message_ID] = rmdir(install_directory_from, 's');
			if 0==status
				warning('backtrace','on');
				warning('Error encountered in removing directory during install.');
				error(['Unable remove directory: %s \n' ...
					'Reason message: %s \n' ...
					'And message_ID: %s\n'],install_directory_from,message,message_ID);
			end
		end

		% Make sure the subfolders were created
		flag_allFoldersThere = 1;
		if ~isempty(dependency_subfolders{1})
			for ith_folder = 1:length(dependency_subfolders)
				subfolder_name = dependency_subfolders{ith_folder};

				% Create the entire path
				subfunction_folder = fullfile(root_directory_name, 'Utilities', dependency_name,subfolder_name);

				% Check if the folder and file exists that is typically created when
				% unzipping.
				if ~exist(subfunction_folder,'dir')
					flag_allFoldersThere = 0;
				end
			end
		end
		% If any are not there, then throw an error
		if flag_allFoldersThere==0
			warning('backtrace','on');
			warning('Error encountered in confirming dependency install.');
			error(['The necessary dependency: %s has an error in install, ' ...
				'or error performing an unzip operation. The subfolders ' ...
				'requested by the code were not found after the unzip ' ...
				'operation. This suggests a bad zip file, or a permissions ' ...
				'error on the local computer, or that folders are ' ...
				'specified that are not present on the remote code ' ...
				'repository.\n'],dependency_name);
		else
			% Clean up the zip file
			delete(zip_file_name);
		end

	end


	% For path creation, if the "DebugTools" package is being installed, the
	% code installs the package, then shifts temporarily into the package to
	% complete the path definitions for MATLAB. If the DebugTools is not
	% already installed, an error is thrown as these tools are needed for the
	% path creation.
	%
	% In other words: DebugTools is a special case because folders not
	% added yet, and we use DebugTools for adding the other directories
	if 1==1
		fcn_INTERNAL_addSubdirectoriesToPath(dependency_folder_name,dependency_subfolders);
	else
		% BELOW IS OLD METHOD THAT USED TO USE DebugTools
		if startsWith(dependency_name,'DebugTools')
			debugTools_function_folder = fullfile(root_directory_name, 'Utilities', dependency_name,'Functions');

			% Move into the folder, run the function, and move back
			cd(debugTools_function_folder);
			fcn_INTERNAL_addSubdirectoriesToPath(dependency_folder_name,dependency_subfolders);
			cd(root_directory_name);
		else
			try
				fcn_INTERNAL_addSubdirectoriesToPath(dependency_folder_name,dependency_subfolders);
			catch
				warning('backtrace','on');
				warning('Error encountered where DebugTools requested but not yet installed.');
				error(['Package installer requires DebugTools package to be ' ...
					'installed first. Please install that before ' ...
					'installing this package']);
			end
		end
	end


	% Finally, the code sets a global flag to indicate that the folders are
	% initialized.  Check this using a command "exist", which takes a
	% character string (the name inside the '' marks, and a type string -
	% in this case 'var') and checks if a variable ('var') exists in matlab
	% that has the same name as the string. The ~ in front of exist says to
	% do the opposite. So the following command basically means: if the
	% variable named 'flag_CodeX_Folders_Initialized' does NOT exist in the
	% workspace, run the code in the if statement. If we look at the bottom
	% of the if statement, we fill in that variable. That way, the next
	% time the code is run - assuming the if statement ran to the end -
	% this section of code will NOT be run twice.

	eval(sprintf('%s = 1;',flag_varname));
end

%% Plot the results (for debugging)?
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
%   _____       _
%  |  __ \     | |
%  | |  | | ___| |__  _   _  __ _
%  | |  | |/ _ \ '_ \| | | |/ _` |
%  | |__| |  __/ |_) | |_| | (_| |
%  |_____/ \___|_.__/ \__,_|\__, |
%                            __/ |
%                           |___/
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
if flag_do_plots

	% Nothing to do!



end

if flag_do_debug
	fprintf(1,'ENDING function: %s, in file: %s\n\n',st(1).name,st(1).file);
end

end % Ends fcn_INTERNAL_installDependencies


%% fcn_INTERNAL_confirmDebugToolsIsFirstOnInstallList
function [confirmedList, confirmedDependencyFolders] = ...
	fcn_INTERNAL_confirmDebugToolsIsFirstOnInstallList(dependencyURLs, dependencySubfolders)
% Make a list of all repos that are requested to be installed. Make sure
% DebugTools is the first one.

flagsRepoStringsIncludeDebug = contains(dependencyURLs,'DebugTools');
NreposNotDebug = sum(~flagsRepoStringsIncludeDebug);
% Debug repo is requested, but is not first on list. Rearrange list
confirmedList = cell(NreposNotDebug+1,1);
confirmedDependencyFolders = cell(NreposNotDebug+1,1);
confirmedList{1} = 'https://github.com/ivsg-psu/Errata_Tutorials_DebugTools';
confirmedDependencyFolders{1,:} = {'Functions', 'Data'};
NreposThusFar = 1;
for ith_URL = 1:length(dependencyURLs)
	if flagsRepoStringsIncludeDebug(ith_URL)==0
		NreposThusFar = NreposThusFar+1;
		confirmedList{NreposThusFar,1} = dependencyURLs{ith_URL};
		confirmedDependencyFolders{NreposThusFar,1} = dependencySubfolders{ith_URL};
	end
end
end % Ends fcn_INTERNAL_confirmDebugToolsIsFirstOnInstallList

%% function fcn_INTERNAL_clearUtilitiesFromPathAndFolders
function fcn_INTERNAL_clearUtilitiesFromPathAndFolders
% Clear out the variables
clear global flag* FLAG*
clear flag*
clear path

% Clear out any path directories under Utilities. The path's folders are
% separated by pathsep: ';' on Windows but ':' on Mac and Linux, where
% splitting on ';' found nothing to remove (W011, from VDCore)
path_dirs = regexp(path,pathsep,'split');
utilities_dir = fullfile(pwd,filesep,'Utilities');
for ith_dir = 1:length(path_dirs)
	utility_flag = strfind(path_dirs{ith_dir},utilities_dir);
	if ~isempty(utility_flag)
		rmpath(path_dirs{ith_dir});
	end
end

% Delete the Utilities folder, to be extra clean!
if  exist(utilities_dir,'dir')
	[status,message,message_ID] = rmdir(utilities_dir,'s');
	if 0==status
		warning('backtrace','on');
		warning('Error encountered where Utilities folder could not be deleted.');
		error('Unable remove directory: %s \nReason message: %s \nand message_ID: %s\n',utilities_dir, message,message_ID);
	end
end

end % Ends fcn_INTERNAL_clearUtilitiesFromPathAndFolders

%% fcn_INTERNAL_initializeUtilities
function  fcn_INTERNAL_initializeUtilities(library_name,library_folders,library_url,this_project_folders)
% Reset all flags for installs to empty
clear global FLAG*

fprintf(1,'Installing utilities necessary for code ...\n');

% Dependencies and Setup of the Code
% This code depends on several other libraries of codes that contain
% commonly used functions. We check to see if these libraries are installed
% into our "Utilities" folder, and if not, we install them and then set a
% flag to not install them again.

% Set up libraries
for ith_library = 1:length(library_name)
	dependency_name = library_name{ith_library};
	dependency_subfolders = library_folders{ith_library};
	dependency_url = library_url{ith_library};

	fprintf(1,'\tAdding library: %s ...',dependency_name);
	fcn_INTERNAL_installDependencies(dependency_name, dependency_subfolders, dependency_url);
	clear dependency_name dependency_subfolders dependency_url
	fprintf(1,'Done.\n');
end

% Set dependencies for this project specifically
fcn_INTERNAL_addSubdirectoriesToPath(pwd,this_project_folders);

disp('Done setting up libraries, adding each to MATLAB path, and adding current repo folders to path.');
end % Ends fcn_INTERNAL_initializeUtilities

%% fcn_INTERNAL_extractOwnerAndRepoFromURL
function [owner, repoName] = fcn_INTERNAL_extractOwnerAndRepoFromURL(thisURL)
% Pull out owner and repoName from URL name
remainderAfterGitHub = extractAfter(thisURL,'github.com/');
owner = extractBefore(remainderAfterGitHub,'/');
remainderAfterOwner = extractAfter(remainderAfterGitHub,'/');
if contains(remainderAfterOwner,'/')
	repoName = extractBefore(remainderAfterOwner,'/');
else
	repoName = remainderAfterOwner;
end
end % Ends fcn_INTERNAL_extractOwnerAndRepoFromURL

%% function fcn_INTERNAL_checkForPriorDebugInstall
function flag_previousInstallFound = fcn_INTERNAL_checkForPriorDebugInstall

% Initialize default outputs
flag_previousInstallFound = false;


% Navigate to the Utilities directory
utilitiesFolderSearch = fullfile(pwd,'Utilities');
if exist(utilitiesFolderSearch,'dir')
	% Were any DebugTools installs found? (The old search pattern,
	% 'DebugTools*.', needs a name ending in '.' on Mac and Linux, so it
	% likely found nothing there)
	if ~isempty(fcn_INTERNAL_findNewestReleaseFolder(utilitiesFolderSearch,'DebugTools'))
		flag_previousInstallFound = true; % Mark flag that it was found
	end
end


end % Ends fcn_INTERNAL_checkForPriorDebugInstall

%% fcn_INTERNAL_findNewestReleaseFolder
function newestName = fcn_INTERNAL_findNewestReleaseFolder(searchFolder, shortName)
% Returns the name of the newest installed release of shortName inside
% searchFolder (for example DebugTools_2026_12_03 inside Utilities), or ''
% if there is none. "Newest" is decided by the date in the folder name,
% not by alphabetical order: alphabetically, an old DebugTools_v2023_01_18
% sorts AFTER DebugTools_2026_12_03, because 'v' comes after '2'. A letter
% right after the date (DebugTools_2026_12_03b) counts as a later release
% on the same day. A name with no date counts as the oldest.
newestName = '';
listing = dir(fullfile(searchFolder, cat(2, shortName, '_*')));
listing = listing([listing.isdir]);
if isempty(listing)
	return
end
folderNames = {listing.name};
sortKeys = cell(size(folderNames));
for ith_name = 1:length(folderNames)
	dateParts = regexp(folderNames{ith_name}, '(\d{4})[_.](\d{2})[_.](\d{2})([a-z]?)', 'tokens', 'once');
	if isempty(dateParts)
		sortKeys{ith_name} = '';
	else
		sortKeys{ith_name} = cat(2, dateParts{:}); % e.g. '20261203b'
	end
end
[~, sortOrder] = sort(sortKeys);
newestName = folderNames{sortOrder(end)};
end % Ends fcn_INTERNAL_findNewestReleaseFolder

%% fcn_INTERNAL_copyInstallerIntoRepo
function fcn_INTERNAL_copyInstallerIntoRepo(root_directory_name, debugToolsInstallFolder)
% Copies the installer of the DebugTools release in debugToolsInstallFolder
% into <root_directory_name>\Installer, so the repo can install DebugTools
% next time even before DebugTools is on the path. Not used inside the
% DebugTools repo itself (W008).

% Does the directory "Installer" exist?
installler_folder_name = fullfile(root_directory_name,'Installer');
if ~exist(installler_folder_name,'dir')
	% If we are in here, the directory does not exist. So create it
	% using mkdir
	[success_flag,error_message,message_ID] = mkdir(root_directory_name,'Installer');

	% Did it work?
	if ~success_flag
		warning('backtrace','on');
		warning('Difficulty creating installer directory');
		error('Unable to make the Installer directory. Reason: %s with message ID: %s\n',error_message,message_ID);
	elseif ~isempty(error_message)
		warning('backtrace','on');
		warning('The Installer directory was created, but with a warning: %s\n and message ID: %s\n(continuing)\n',error_message, message_ID);
	end
end

sourceFileName = 'fcn_DebugTools_autoInstallRepos.m';
fullSourcePath = fullfile(debugToolsInstallFolder,'Functions',sourceFileName);
if exist(fullSourcePath,'file')~=2
	warning('backtrace','on');
	warning('Difficulty finding installer file.');
	error('Unable to find Installer file: \n\t%s\nfor copy into the Install folder. Exiting.',fullSourcePath);
end

fprintf(1,'\tCopying function %s to Installer folder...', sourceFileName)

[success_flag,error_message,message_ID] = copyfile(fullSourcePath,installler_folder_name,'f');

% Did it work?
if ~success_flag
	warning('backtrace','on');
	warning('Error encountered in copying into Installer directory.');
	error('Unable to copy source: \n\t%s\nTo the Installer directory: \n\t%s\n. Reason: \n\t%s\nWith message ID:\n\t %s\n',fullSourcePath, installler_folder_name, error_message, message_ID);
elseif ~isempty(error_message)
	warning('backtrace','on');
	warning('The copy succeeded but with a warning: %s\n and message ID: %s\n(continuing)\n',error_message, message_ID);
else
	fprintf(1,'Done.\n');
end
end % Ends fcn_INTERNAL_copyInstallerIntoRepo

%% fcn_INTERNAL_isReleaseNewer
function flagIsNewer = fcn_INTERNAL_isReleaseNewer(candidateName, referenceName)
% True if release candidateName is strictly newer than referenceName, by
% the date in their names (the same rule as
% fcn_INTERNAL_findNewestReleaseFolder: YYYY_MM_DD, then an optional
% letter for a later release the same day). A name with no date is never
% newer.
candidateKey = fcn_INTERNAL_releaseKey(candidateName);
referenceKey = fcn_INTERNAL_releaseKey(referenceName);
if isempty(candidateKey) || strcmp(candidateKey, referenceKey)
	flagIsNewer = false;
	return
end
[~, sortOrder] = sort({referenceKey, candidateKey});
flagIsNewer = (sortOrder(end)==2);
end % Ends fcn_INTERNAL_isReleaseNewer

%% fcn_INTERNAL_releaseKey
function releaseKey = fcn_INTERNAL_releaseKey(releaseName)
% '20261203b' for 'DebugTools_2026_12_03b'; '' if the name has no date
dateParts = regexp(char(releaseName), '(\d{4})[_.](\d{2})[_.](\d{2})([a-z]?)', 'tokens', 'once');
if isempty(dateParts)
	releaseKey = '';
else
	releaseKey = cat(2, dateParts{:});
end
end % Ends fcn_INTERNAL_releaseKey

%% fcn_INTERNAL_checkRateLimitGuard
function [flag_useInstalledOnly, rateLimitMessage] = fcn_INTERNAL_checkRateLimitGuard(rateLimitThreshold)
% W010 (D024, D025): asks GitHub how many API requests are left this hour
% (asking is free). Fewer than rateLimitThreshold: returns true, so this
% run uses only what is already installed, and a message saying what
% happened, when to come back, and that it is not the user's fault.
% A "force" lasts one run: the environment variable is cleared as soon as
% it is read, so the next run is guarded again.
flag_useInstalledOnly = false;
rateLimitMessage = '';

[remaining, resetTime, limit] = fcn_INTERNAL_queryGitHubRateLimit();

forceText = getenv('MATLABFLAG_DEBUGTOOLS_FORCE_GITHUB_UNDER_LIMIT');
setenv('MATLABFLAG_DEBUGTOOLS_FORCE_GITHUB_UNDER_LIMIT','');
flag_force = ~isempty(forceText) && ~strcmp(strtrim(forceText),'0');

if isnan(remaining)
	% Q031: A. The count is unknown, which says nothing about the limit
	fprintf(1,'\tNote: could not ask GitHub how many requests are left this hour; continuing as usual.\n');
	return
end
if remaining >= rateLimitThreshold
	return
end

minutesToReset = max(1, ceil(minutes(resetTime - datetime('now','TimeZone','local'))));
rateLimitMessage = sprintf(['GitHub allows only %d requests per hour from each network address, and everyone ' ...
	'on the same network shares them (a whole classroom, for example). Only %d are left right now. ' ...
	'This is not caused by your code or by anything you did. To keep from using up the rest, ' ...
	'this installer will not contact GitHub until %s (about %d minutes from now).'], ...
	limit, remaining, char(resetTime,'HH:mm'), minutesToReset);

saved = warning("query","backtrace");
warning("off","backtrace");
if flag_force
	warning(['Only %d GitHub requests are left this hour, but MATLABFLAG_DEBUGTOOLS_FORCE_GITHUB_UNDER_LIMIT was set, ' ...
		'so this run contacts GitHub anyway. The flag has now been cleared: the next run is guarded again.'], remaining);
else
	% The warning itself is given by the caller, which knows whether
	% anything is installed to fall back on
	flag_useInstalledOnly = true;
end
warning(saved);
end % Ends fcn_INTERNAL_checkRateLimitGuard

%% fcn_INTERNAL_forceHelpText
function helpText = fcn_INTERNAL_forceHelpText
% How an expert can contact GitHub anyway, for one run (D024, D025)
helpText = sprintf(['(Only if you are sure, since it can use up the rest for everyone on this network: ' ...
	'run  setenv(''MATLABFLAG_DEBUGTOOLS_FORCE_GITHUB_UNDER_LIMIT'',''1'')  and then run this again. ' ...
	'It works for one run only.)']);
end % Ends fcn_INTERNAL_forceHelpText

%% fcn_INTERNAL_writeInstallMarker
function fcn_INTERNAL_writeInstallMarker(releaseFolder, repoURL)
% Writes installedFrom.txt into an installed release folder: one line, the
% URL of the repo it came from. Offline (or near GitHub's limit) the
% installer finds a repo's installed release by this file (W010, D026),
% since a folder name such as PlotRoad_v2026_02_23 does not say which repo
% URL it belongs to. Not rewritten when it already holds this URL.
markerFile = fullfile(releaseFolder, 'installedFrom.txt');
if isfile(markerFile) && strcmp(fcn_INTERNAL_normalizeRepoURL(fileread(markerFile)), fcn_INTERNAL_normalizeRepoURL(repoURL))
	return
end
fileID = fopen(markerFile, 'w');
if fileID < 0
	% Not fatal: only offline runs need the file
	fprintf(1,'\tNote: could not write %s\n', markerFile);
	return
end
fprintf(fileID, '%s\n', strtrim(repoURL));
fclose(fileID);
end % Ends fcn_INTERNAL_writeInstallMarker

%% fcn_INTERNAL_findInstalledReleaseByMarker
function releaseName = fcn_INTERNAL_findInstalledReleaseByMarker(utilitiesFolder, repoURL)
% The newest installed release (folder name) in utilitiesFolder whose
% installedFrom.txt names repoURL; '' if none. Newest by the date in the
% folder name (fcn_INTERNAL_releaseKey), not by alphabetical order.
releaseName = '';
listing = dir(utilitiesFolder);
listing = listing([listing.isdir] & ~ismember({listing.name},{'.','..'}));
wantedURL = fcn_INTERNAL_normalizeRepoURL(repoURL);
matchNames = {};
for ith_folder = 1:length(listing)
	markerFile = fullfile(utilitiesFolder, listing(ith_folder).name, 'installedFrom.txt');
	if isfile(markerFile) && strcmp(fcn_INTERNAL_normalizeRepoURL(fileread(markerFile)), wantedURL)
		matchNames{end+1} = listing(ith_folder).name; %#ok<AGROW>
	end
end
if isempty(matchNames)
	return
end
sortKeys = cellfun(@fcn_INTERNAL_releaseKey, matchNames, 'UniformOutput', false);
[~, sortOrder] = sort(sortKeys);
releaseName = matchNames{sortOrder(end)};
end % Ends fcn_INTERNAL_findInstalledReleaseByMarker

%% fcn_INTERNAL_normalizeRepoURL
function normalURL = fcn_INTERNAL_normalizeRepoURL(repoURL)
% The same repo can be written several ways: http or https, a trailing
% "/" or ".git", upper or lower case. This makes them compare equal.
normalURL = lower(strtrim(char(repoURL)));
normalURL = regexprep(normalURL, '^https?://(www\.)?', '');
normalURL = regexprep(normalURL, '(\.git)?/*$', '');
end % Ends fcn_INTERNAL_normalizeRepoURL

%% fcn_INTERNAL_addListedDependencies
function [urlList, subfolderList, parentOfRepo, depthOfRepo, visitedRepoKeys] = ...
	fcn_INTERNAL_addListedDependencies(releaseFolder, ith_parent, urlList, subfolderList, parentOfRepo, depthOfRepo, visitedRepoKeys, maxDepth)
% W012: reads the dependencies.json of the repo installed in releaseFolder
% (item ith_parent of the list) and adds to the end of the list each repo
% it names that is not on the list yet. DebugTools is never added: it is
% always first. A chain deeper than maxDepth stops with the chain printed.
% W017 (D043, Q060: A): a library with no list is named, but only when
% debugging is on (MATLABFLAG_DEBUGTOOLS_FLAG_DO_DEBUG = 1), for the
% maintainer: until most libraries ship a list, it would be noise for
% students. DebugTools itself (item 1) needs nothing and is skipped.
if ith_parent > 1 && ~isfile(fullfile(releaseFolder, 'dependencies.json')) && ...
		strcmp(strtrim(getenv('MATLABFLAG_DEBUGTOOLS_FLAG_DO_DEBUG')), '1')
	[~, folderName] = fileparts(releaseFolder);
	fprintf(1,'\tDebug note: %s has no dependencies.json, so any libraries it needs are installed only if a repo lists them.\n', folderName);
end
dependencyList = fcn_INTERNAL_readDependencyList(releaseFolder);
for ith_dependency = 1:length(dependencyList)
	thisKey = fcn_INTERNAL_normalizeRepoURL(dependencyList(ith_dependency).URL);
	if any(strcmp(visitedRepoKeys, thisKey)) || contains(thisKey, 'debugtools')
		continue
	end
	% W017 (case C11): a library from outside the IVSG organization on
	% GitHub is installed, with a note, since IVSG does not look after it
	[owner, repoName] = fcn_INTERNAL_extractOwnerAndRepoFromURL(dependencyList(ith_dependency).URL);
	if ~strcmpi(owner, 'ivsg-psu')
		[~, parentName] = fcn_INTERNAL_extractOwnerAndRepoFromURL(urlList{ith_parent});
		fprintf(1,'\tNote: %s (needed by %s) is not an IVSG repo (it is not under github.com/ivsg-psu). Use it with caution.\n', ...
			repoName, parentName);
	end
	newDepth = depthOfRepo(ith_parent) + 1;
	if newDepth > maxDepth
		% Name every repo in the chain, from the top down
		[~, chainNames] = fcn_INTERNAL_extractOwnerAndRepoFromURL(dependencyList(ith_dependency).URL);
		chainNames = {chainNames};
		ith_link = ith_parent;
		while ith_link > 0
			[~, linkName] = fcn_INTERNAL_extractOwnerAndRepoFromURL(urlList{ith_link});
			chainNames = [{linkName}, chainNames]; %#ok<AGROW>
			ith_link = parentOfRepo(ith_link);
		end
		error('fcn_DebugTools_autoInstallRepos:tooDeep', ...
			['Libraries needing other libraries go more than %d deep, which most likely means a mistake in a ' ...
			'dependencies.json file. The chain:\n    %s'], maxDepth, strjoin(chainNames, ' -> '));
	end
	urlList{end+1,1}       = dependencyList(ith_dependency).URL; %#ok<AGROW>
	subfolderList{end+1,1} = dependencyList(ith_dependency).Subfolders; %#ok<AGROW>
	parentOfRepo(end+1,1)  = ith_parent; %#ok<AGROW>
	depthOfRepo(end+1,1)   = newDepth; %#ok<AGROW>
	visitedRepoKeys{end+1,1} = thisKey; %#ok<AGROW>
end
end % Ends fcn_INTERNAL_addListedDependencies

%% fcn_INTERNAL_repoNotFoundText
function messageText = fcn_INTERNAL_repoNotFoundText(repoURL, neededByText, originalMessage)
% The error text when GitHub gives no release for a repo on the list
% (W017, case C12): which repo, who needs it, the likely causes, and what
% GitHub said
messageText = sprintf(['GitHub gave no release for %s%s.\n' ...
	'Likely causes: the address is misspelled; the repo has no release yet; or the repo is private. ' ...
	'Every library an IVSG repo needs must be a public repo with at least one release, ' ...
	'since students install it without a GitHub login.\n' ...
	'What GitHub said: %s'], repoURL, neededByText, strtrim(originalMessage));
end % Ends fcn_INTERNAL_repoNotFoundText

%% fcn_INTERNAL_neededByText
function neededByText = fcn_INTERNAL_neededByText(urlList, parentOfRepo, ith_repo)
% ' (needed by <repo>)' for a repo added from another repo's
% dependencies.json; '' for a repo this repo asked for itself (W012)
neededByText = '';
if parentOfRepo(ith_repo) > 0
	[~, parentName] = fcn_INTERNAL_extractOwnerAndRepoFromURL(urlList{parentOfRepo(ith_repo)});
	neededByText = sprintf(' (needed by %s)', parentName);
end
end % Ends fcn_INTERNAL_neededByText

%% fcn_INTERNAL_findThisRepoURL
function repoURL = fcn_INTERNAL_findThisRepoURL(rootFolder)
% The GitHub address of the repo in rootFolder, read from its git settings
% (.git/config, remote "origin"); '' when there is none, for example in a
% folder unzipped from a release (W012)
repoURL = '';
configFile = fullfile(rootFolder, '.git', 'config');
if ~isfile(configFile)
	return
end
urlTokens = regexp(fileread(configFile), '\[remote "origin"\][^\[]*?url\s*=\s*(\S+)', 'tokens', 'once');
if ~isempty(urlTokens)
	repoURL = urlTokens{1};
end
end % Ends fcn_INTERNAL_findThisRepoURL

%% fcn_INTERNAL_readDependencyList
function dependencyList = fcn_INTERNAL_readDependencyList(repoFolder)
% Reads <repoFolder>/dependencies.json (W012, D031). Returns a struct array
% (one row per repo needed) with fields Name, URL, Subfolders and Prefix.
% No file: an empty list (releases made before W012 have none).
% fcn_DebugTools_autoInstallRepos has a copy of this function: change both.
dependencyList = reshape(struct('Name',{},'URL',{},'Subfolders',{},'Prefix',{}), 0, 1);
listFile = fullfile(repoFolder, 'dependencies.json');
if ~isfile(listFile)
	return
end
listText = fileread(listFile);
% A byte-order mark (Windows Notepad may add one) is not part of the list
if startsWith(listText, char(65279))
	listText = listText(2:end);
elseif startsWith(listText, char([239 187 191]))
	listText = listText(4:end);
end
% An empty file, or one of only spaces, lists nothing (W017, case C2)
if all(isspace(listText))
	return
end
try
	rawList = jsondecode(listText);
catch ME
	error('fcn_DebugTools_readDependencyList:badFile', 'Could not read the dependency list %s: %s', listFile, ME.message);
end
if isempty(rawList)
	return
end
% Entries with the same fields come back as a struct array, entries with
% different fields (for example, only some with "Prefix") as a cell array
if isstruct(rawList)
	rawList = num2cell(rawList);
elseif ~iscell(rawList)
	error('fcn_DebugTools_readDependencyList:badFile', ...
		'The dependency list %s must be a list, [...], of entries like {"Name": ..., "URL": ..., "Subfolders": [...]}.', listFile);
end
for ith_entry = 1:numel(rawList)
	thisEntry = rawList{ith_entry};
	if ~isstruct(thisEntry) || ~all(isfield(thisEntry, {'Name','URL','Subfolders'}))
		error('fcn_DebugTools_readDependencyList:badEntry', ...
			'Entry %d of the dependency list %s needs the fields "Name", "URL" and "Subfolders".', ith_entry, listFile);
	end
	subfolders = thisEntry.Subfolders;
	if ischar(subfolders)
		subfolders = {subfolders};
	elseif isempty(subfolders)
		subfolders = {};
	end
	if ~ischar(thisEntry.Name) || ~ischar(thisEntry.URL) || ~iscellstr(subfolders)
		error('fcn_DebugTools_readDependencyList:badEntry', ...
			'Entry %d of the dependency list %s: "Name" and "URL" must be text, and "Subfolders" a list of folder names.', ith_entry, listFile);
	end
	% Each subfolder must be a plain folder name inside the library, so a
	% list can never put a folder outside it on the path (W017, case C5)
	isNotPlain = cellfun(@(name) isempty(name) || any(ismember(name, '/\:')) || ...
		strcmp(name, '.') || strcmp(name, '..'), subfolders);
	if any(isNotPlain)
		error('fcn_DebugTools_readDependencyList:badEntry', ...
			'Entry %d of the dependency list %s: "Subfolders" must be plain folder names, with no slashes, drive letters, "." or "..": %s', ...
			ith_entry, listFile, strjoin(subfolders(isNotPlain), ', '));
	end
	prefix = thisEntry.Name;
	if isfield(thisEntry, 'Prefix') && ischar(thisEntry.Prefix) && ~isempty(thisEntry.Prefix)
		prefix = thisEntry.Prefix;
	end
	dependencyList(ith_entry,1) = struct('Name', thisEntry.Name, 'URL', thisEntry.URL, ...
		'Subfolders', {reshape(subfolders, 1, [])}, 'Prefix', prefix);
end
% One Name must mean one repo: the same Name with two different URLs stops,
% naming both (W017, case C8). The same repo listed twice is left for the
% installer, which uses it once. URLs are compared as the installer does:
% http or https, "www.", a trailing "/" or ".git" and case do not matter.
simpleURLs = regexprep(lower(strtrim({dependencyList.URL})), '^https?://(www\.)?', '');
simpleURLs = regexprep(simpleURLs, '(\.git)?/*$', '');
for ith_entry = 1:numel(dependencyList)
	sameName = strcmp({dependencyList.Name}, dependencyList(ith_entry).Name);
	otherURL = find(sameName & ~strcmp(simpleURLs, simpleURLs{ith_entry}), 1);
	if ~isempty(otherURL)
		error('fcn_DebugTools_readDependencyList:nameConflict', ...
			'The dependency list %s gives the Name "%s" to two different repos: %s and %s', ...
			listFile, dependencyList(ith_entry).Name, dependencyList(ith_entry).URL, dependencyList(otherURL).URL);
	end
end
end % Ends fcn_INTERNAL_readDependencyList

%% fcn_INTERNAL_queryGitHubRateLimit
function [remaining, resetTime, limit] = fcn_INTERNAL_queryGitHubRateLimit()
% A copy of the main code of fcn_DebugTools_queryGitHubRateLimit (keep
% them the same; TEST 20008 of the installer's test script checks). How
% many GitHub API requests are left this hour for this network address;
% asking does not use one up. NaN/NaT when GitHub cannot be asked.

% Unknown until GitHub answers
remaining = NaN;
resetTime = NaT;
limit = NaN;

% Tests can fake the count, so that the near-the-limit cases can be
% checked without using up real requests
fakeRemaining = getenv('MATLABFLAG_DEBUGTOOLS_TEST_RATELIMIT_REMAINING');
if ~isempty(fakeRemaining)
	remaining = str2double(fakeRemaining);
	limit = 60;
	resetTime = datetime('now','TimeZone','local') + minutes(30);
else
	try
		% "Connection: close": a new connection every time (B002)
		options = weboptions('Timeout', 10, 'HeaderFields', {'Connection','close'});
		rateStruct = webread('https://api.github.com/rate_limit', options);
		remaining = double(rateStruct.resources.core.remaining);
		limit = double(rateStruct.resources.core.limit);
		% GitHub gives the reset time in seconds since 1970 (UTC)
		resetTime = datetime(double(rateStruct.resources.core.reset), 'ConvertFrom', 'posixtime', 'TimeZone', 'UTC');
		resetTime.TimeZone = 'local';
	catch
		% No answer: the outputs stay unknown (NaN, NaT)
	end
end
end % Ends fcn_INTERNAL_queryGitHubRateLimit

%% fcn_INTERNAL_clearHandOffFlag
function fcn_INTERNAL_clearHandOffFlag
% Ends a hand-off: lets later calls hand off again
global FLAG_DEBUGTOOLS_AUTOINSTALL_HANDOFF_RUNNING %#ok<GVMIS> (see "Hand off" in the main function)
FLAG_DEBUGTOOLS_AUTOINSTALL_HANDOFF_RUNNING = [];
end % Ends fcn_INTERNAL_clearHandOffFlag


%% fcn_INTERNAL_isThisComputerOnline
function [isOnline] = fcn_INTERNAL_isThisComputerOnline(varargin)

% fcn_INTERNAL_isThisComputerOnline
% returns true if this computer is online, false if not. An INTERNAL copy
% of fcn_DebugTools_isThisComputerOnline (first output only), kept here
% because the installer runs before DebugTools is on the path. It tries
% these checks in order and stops at the first one that finds the
% internet:
%  * the "webread" command with a secure "https://" prefix;
%  * the "webread" command with an unsecure "http://" prefix;
%  * one system-level "ping" to '8.8.8.8', the Google Public DNS server,
%    with this operating system's own ping command, counted only for a
%    real reply (fcn_INTERNAL_isOnlineByPing).
% If all these fail, it marks the computer as being offline.
% The Java "isReachable" check is also run and printed, but it does NOT
% decide: it can say "reachable" with no network.
%
% FORMAT:
%
%     [isOnline] = fcn_INTERNAL_isThisComputerOnline((url), (timeout), (figNum))
%
% INPUTS:
%
%      (none)
%
%      (OPTIONAL INPUTS)
%
%      url: if given as a string, the URL to use for testing, without
%      "https://". Default is 'google.com'.
%
%      timeout: the timeout in milliseconds to use. Default is 1000 ms.
%
%      figNum: a figure number to plot results. If set to -1, skips any
%      input checking or debugging, no figures will be generated, and sets
%      up code to maximize speed. 
%
% OUTPUTS:
%
%      isOnline: a logical value that is true if the computer is online,
%      false if not 
%
% DEPENDENCIES:
%
%      fcn_DebugTools_checkInputsToFunctions
%
% EXAMPLES:
%
%     See the script: script_test_fcn_INTERNAL_isThisComputerOnline
%     for a full test suite.
%
% This function was written on 2026_10_07 by S. Brennan
% Questions or comments? sbrennan@psu.edu

% REVISION HISTORY:
% 
% 2026_10_07 by Sean Brennan, sbrennan@psu.edu
% - In fcn_INTERNAL_isThisComputerOnline
%   * Wrote the code originally
%   * Used fcn_DebugTools_is+OnlineFromThisComputerAndUser as starter
% 
% 2026_11_16 by Sean Brennan, sbrennan@psu.edu
% - In fcn_INTERNAL_isThisComputerOnline
%   * Changed default URL to Google's DNS to avoid issues with MacOS
% 
% 2026_11_17 by Sean Brennan, sbrennan@psu.edu
% - In fcn_INTERNAL_isThisComputerOnline
%   * Added a multi-tier test to work across system OS installs including
%   % - Webread with secure URL
%   % - Webread with unsecure URL
%   % - Ping to googles DNS
%
% 2026_12_03 by Sean Brennan, sbrennan@psu.edu (drafted with Claude)
% - In fcn_INTERNAL_isThisComputerOnline
%   * BUG FIX (VDCore W068; same fix as fcn_DebugTools_isThisComputerOnline,
%   % 2026_12_02): offline Macs were always called online. The ping
%   % check ran the Windows command on every system; it is now
%   % fcn_INTERNAL_isOnlineByPing (each system's own command, online
%   % only for a real reply).
%   * Java isReachable no longer decides (it can report reachable with
%   % no network); it is still run and printed.
%   * The printout says which check decided.

% TO-DO:
% 2026_10_07 by Sean Brennan, sbrennan@psu.edu
% - Add to-do items here

%% Debugging and Input checks

% Check if flag_max_speed set. This occurs if the figNum variable input
% argument (varargin) is given a number of -1, which is not a valid figure
% number.
MAX_NARGIN = 3; % The largest Number of argument inputs to the function
flag_max_speed = 0;
if (nargin==MAX_NARGIN && isequal(varargin{end},-1))
    flag_do_debug = 0; %     % Flag to plot the results for debugging
    flag_check_inputs = 0; % Flag to perform input checking
    flag_max_speed = 1;
else
    % Check to see if we are externally setting debug mode to be "on"
    flag_do_debug = 0; %     % Flag to plot the results for debugging
    flag_check_inputs = 1; % Flag to perform input checking
    MATLABFLAG_DEBUGTOOLS_FLAG_CHECK_INPUTS = getenv("MATLABFLAG_DEBUGTOOLS_FLAG_CHECK_INPUTS");
    MATLABFLAG_DEBUGTOOLS_FLAG_DO_DEBUG = getenv("MATLABFLAG_DEBUGTOOLS_FLAG_DO_DEBUG");
    if ~isempty(MATLABFLAG_DEBUGTOOLS_FLAG_CHECK_INPUTS) && ~isempty(MATLABFLAG_DEBUGTOOLS_FLAG_DO_DEBUG)
        flag_do_debug = str2double(MATLABFLAG_DEBUGTOOLS_FLAG_DO_DEBUG); 
        flag_check_inputs  = str2double(MATLABFLAG_DEBUGTOOLS_FLAG_CHECK_INPUTS);
    end
end

% flag_do_debug = 1;

if flag_do_debug
    st = dbstack; %#ok<*UNRCH>
    fprintf(1,'STARTING function: %s, in file: %s\n',st(1).name,st(1).file);
    debug_figNum = 999978;
else
    debug_figNum = [];
end

%% check input arguments
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
%   _____                   _
%  |_   _|                 | |
%    | |  _ __  _ __  _   _| |_ ___
%    | | | '_ \| '_ \| | | | __/ __|
%   _| |_| | | | |_) | |_| | |_\__ \
%  |_____|_| |_| .__/ \__,_|\__|___/
%              | |
%              |_|
% See: http://patorjk.com/software/taag/#p=display&f=Big&t=Inputs
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%

if 0 == flag_max_speed
    if flag_check_inputs == 1
        % Are there the right number of inputs?
        narginchk(0,MAX_NARGIN);

        % if nargin>=2
        %     % Check the variableTypeString input, make sure it is characters
        %     if ~ischar(variableTypeString)
        %         error('The variableTypeString input must be a character type, for example: ''Path'' ');
        %     end
        % end

    end
end

% Does user want to specify url?
url = 'google.com';
% url = 'github.com';
if 1 <= nargin
    input = varargin{1};
    if ~isempty(input)
		url = input;
    end
end

% Does user want to specify timeout?
timeout = 1000;
if 2 <= nargin
    input = varargin{2};
    if ~isempty(input)
		timeout = input;
    end
end


% Check to see if user specifies figNum?
flag_do_plots = 0; % Default is to NOT show plots
if (0==flag_max_speed) && (MAX_NARGIN == nargin) 
    temp = varargin{end};
    if ~isempty(temp)
        figNum = temp;
        flag_do_plots = 1;
    end
end


%% Main code starts here
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
%   __  __       _
%  |  \/  |     (_)
%  | \  / | __ _ _ _ __
%  | |\/| |/ _` | | '_ \
%  | |  | | (_| | | | | |
%  |_|  |_|\__,_|_|_| |_|
%
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%

% Initialize variables
isOnline = false;
isOnline_JavaIsReachable = -1;
isOnline_webreadSecure = -1;
isOnline_webreadUnsecure = -1;
isOnline_ping = -1;
pingCommand = '';
decidedBy = 'none';

% Java isReachable: run and REPORTED, but it does not decide. It can say
% "reachable" with no network: without administrator rights it tries a
% TCP connection on port 7, and a refused connection counts as reachable
% (OpenJDK bug JDK-5067312). Same as fcn_DebugTools_isThisComputerOnline.
try
	addr = java.net.InetAddress.getByName(url);
	isOnline_JavaIsReachable = double(addr.isReachable(timeout)); % timeout ms
catch
	isOnline_JavaIsReachable = 0;
end

% Check using webread secure: a real web page must come back
if ~isOnline
	try

		% weboptions counts its Timeout in SECONDS; timeout is in
		% milliseconds (B001: 1000 ms became 1000 s, so an offline check hung)
		% "Connection: close": a new connection every time (B002: a reused
		% connection, dead after the network dropped, waited ~20 s)
		options = weboptions('Timeout', timeout/1000, 'HeaderFields', {'Connection','close'});

		%  webread('https://github.com', options);
		webread(cat(2,'https://',url), options);

		isOnline_webreadSecure = true;

	catch

		isOnline_webreadSecure = false;

	end
	
	isOnline = isOnline || isOnline_webreadSecure;
	if isOnline
		decidedBy = 'WebreadSecure';
	end

end


% Check again, using webread unsecure
if ~isOnline
	try

		% weboptions counts its Timeout in SECONDS; timeout is in
		% milliseconds (B001: 1000 ms became 1000 s, so an offline check hung)
		% "Connection: close": a new connection every time (B002: a reused
		% connection, dead after the network dropped, waited ~20 s)
		options = weboptions('Timeout', timeout/1000, 'HeaderFields', {'Connection','close'});

		%  webread('https://github.com', options);
		webread(cat(2,'http://',url), options);

		isOnline_webreadUnsecure = true;

	catch

		isOnline_webreadUnsecure = false;

	end

	isOnline = isOnline || isOnline_webreadUnsecure;
	if isOnline
		decidedBy = 'WebreadUnsecure';
	end

end


% Check again, using one system-level ping to Google's DNS server - this
% could work if the web is blocked. Each operating system's own ping
% command, counted only for a real reply (the old Windows-only command
% called every offline Mac "online"; VDCore W068).
if ~isOnline
	try
		[isOnline_ping, pingCommand] = fcn_INTERNAL_isOnlineByPing('8.8.8.8', timeout);
		isOnline_ping = double(isOnline_ping);
	catch
		isOnline_ping = 0;
	end

	isOnline = isOnline || (isOnline_ping==1);
	if isOnline
		decidedBy = 'Ping';
	end

end

isOnline = logical(isOnline);


%% Plot the results (for debugging)?
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
%   _____       _
%  |  __ \     | |
%  | |  | | ___| |__  _   _  __ _
%  | |  | |/ _ \ '_ \| | | |/ _` |
%  | |__| |  __/ |_) | |_| | (_| |
%  |_____/ \___|_.__/ \__,_|\__, |
%                            __/ |
%                           |___/
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
if flag_do_plots

    % Print results
	fprintf(1,'Test results for online verification: \n');
	fprintf(1,'\t isReachable method (Java, reported only) - online?: \t%s\n', fcn_INTERNAL_printOnlineStatus(isOnline_JavaIsReachable));
	fprintf(1,'\t webread secure method - online?:     \t%s\n', fcn_INTERNAL_printOnlineStatus(isOnline_webreadSecure));
	fprintf(1,'\t webread unsecure method - online?:   \t%s\n', fcn_INTERNAL_printOnlineStatus(isOnline_webreadUnsecure));
	fprintf(1,'\t ping method - online?:               \t%s\n', fcn_INTERNAL_printOnlineStatus(isOnline_ping));
	if ~isempty(pingCommand)
		fprintf(1,'\t ping command used: %s\n', pingCommand);
	end
	fprintf(1,'Overall, is computer online?: \t\t\t%s (decided by: %s)\n', ...
		fcn_INTERNAL_printOnlineStatus(isOnline), decidedBy);

end

if flag_do_debug
    fprintf(1,'ENDING function: %s, in file: %s\n\n',st(1).name,st(1).file);
end

end % Ends fcn_INTERNAL_isThisComputerOnline




%% Functions follow
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
%   ______                _   _
%  |  ____|              | | (_)
%  | |__ _   _ _ __   ___| |_ _  ___  _ __  ___
%  |  __| | | | '_ \ / __| __| |/ _ \| '_ \/ __|
%  | |  | |_| | | | | (__| |_| | (_) | | | \__ \
%  |_|   \__,_|_| |_|\___|\__|_|\___/|_| |_|___/
%
% See: https://patorjk.com/software/taag/#p=display&f=Big&t=Functions
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%§

%% fcn_INTERNAL_printOnlineStatus
function statusString = fcn_INTERNAL_printOnlineStatus(status)
if -1==status
	statusString = 'Untested';
elseif 0==status
	statusString = 'Offline';
elseif 1==status
	statusString = ' Online';
else
	error('Unknown status encountered: %.0d',status);
end
end % Ends fcn_INTERNAL_printOnlineStatus (used in isThisComputerOnline)


%% fcn_INTERNAL_isOnlineByPing
function [isOnline, pingCommand, pingOutput] = fcn_INTERNAL_isOnlineByPing(address, timeoutMs)
% Sends ONE ping with the operating system's own ping command and says
% whether a real reply came back. A short INTERNAL copy of
% fcn_DebugTools_isOnlineByPing (positional inputs, no options), kept here
% because the installer runs before DebugTools is on the path. A fix to
% one must be copied to the other.
% The ping commands differ by system (Windows: -n count, -w wait in ms;
% macOS: -c count, -t timeout in s; Linux: -c count, -W wait in s). The
% rule is the same on every system: ONLINE only when ping exits with 0,
% and on Windows only when the output also holds "TTL=" (Windows ping can
% exit with 0 for "Destination host unreachable").
%
% 2026_12_03 by Sean Brennan, sbrennan@psu.edu (drafted with Claude)
% - First write, from fcn_DebugTools_isOnlineByPing (2026_12_02)

timeoutSeconds = max(1, ceil(timeoutMs/1000));
if ispc
	% -n count, -w wait for the reply in milliseconds
	pingCommand = sprintf('ping -n 1 -w %d %s', round(timeoutMs), address);
elseif ismac
	% -c count, -t whole run time in seconds (macOS has no -w)
	pingCommand = sprintf('ping -c 1 -t %d %s', timeoutSeconds, address);
else
	% -c count, -W wait for the reply in seconds (Linux)
	pingCommand = sprintf('ping -c 1 -W %d %s', timeoutSeconds, address);
end

try
	[pingStatus, pingOutput] = system(pingCommand);
catch
	pingStatus = -1;
	pingOutput = '';
end

% Online only for a real reply: exit status 0 on every system; on
% Windows also a reply line with "TTL=" (printed in every language)
isOnline = (pingStatus==0);
if ispc
	isOnline = isOnline && contains(pingOutput, 'TTL=', 'IgnoreCase', true);
end
end % Ends fcn_INTERNAL_isOnlineByPing (used in isThisComputerOnline)




%% fcn_INTERNAL_findLatestGitHubRelease
function latestReleaseStruct = fcn_INTERNAL_findLatestGitHubRelease(owner, repo, varargin) 
% FCN_DEBUGTOOLS_FINDLATESTGITHUBRELEASE Finds and displays the latest release of a GitHub repository.
%
%   fcn_INTERNAL_findLatestGitHubRelease(owner, repo) takes the GitHub repository owner
%   (username or organization) and the repository name as input and
%   displays information about the latest release.
% 
% FORMAT:
% 
%    latestReleaseStruct = fcn_INTERNAL_findLatestGitHubRelease(owner, repo, varargin) 
% 
% INPUTS:
% 
%     owner: a string representing the GitHub repo owner ID. 
% 
%     repo: a string representing the repo name
% 
%     (optional inputs)
%
%     figNum: any number that acts somewhat like a figure number output. 
%     If given, this forces the variable types to be displayed as output 
%     and as well makes the input check process verbose.
% 
% OUTPUTS:
% 
%     (optional outputs)
%
%     latestReleaseStruct: a structure containing the details on the latest
%     release of the repo, including: 
%
%                  url: 'https://api.github.com/repos/ivsg-psu/FieldDataCollection_VisualizingFieldData_PlotRoad/releases/260467643'
%           assets_url: 'https://api.github.com/repos/ivsg-psu/FieldDataCollection_VisualizingFieldData_PlotRoad/releases/260467643/assets'
%           upload_url: 'https://uploads.github.com/repos/ivsg-psu/FieldDataCollection_VisualizingFieldData_PlotRoad/releases/260467643/assets{?name,label}'
%             html_url: 'https://github.com/ivsg-psu/FieldDataCollection_VisualizingFieldData_PlotRoad/releases/tag/PlotRoad_v2025_11_06'
%                   id: 260467643
%               author: [1×1 struct]
%              node_id: 'RE_kwDOMjekAc4Phmu7'
%             tag_name: 'PlotRoad_v2025_11_06'
%     target_commitish: 'main'
%                 name: 'PlotRoad_v2025_11_06'
%                draft: 0
%            immutable: 0
%           prerelease: 0
%           created_at: '2025-11-07T02:44:51Z'
%           updated_at: '2025-11-07T02:47:10Z'
%         published_at: '2025-11-07T02:47:10Z'
%               assets: []
%          tarball_url: 'https://api.github.com/repos/ivsg-psu/FieldDataCollection_VisualizingFieldData_PlotRoad/tarball/PlotRoad_v2025_11_06'
%          zipball_url: 'https://api.github.com/repos/ivsg-psu/FieldDataCollection_VisualizingFieldData_PlotRoad/zipball/PlotRoad_v2025_11_06'
%                 body: (the changelog)
% 
% 
% DEPENDENCIES:
% 
%    (none)
% 
% EXAMPLES:
% 
%     owner = 'ivsg-psu';
%     repo = 'FieldDataCollection_VisualizingFieldData_PlotRoad';
%     latestRelease = fcn_INTERNAL_findLatestGitHubRelease(owner, repo)
% 
% This function was written on 2021_12_12 by S. Brennan by modifying the
% similar function from the MapGen class.
%
% Questions or comments? contact sbrennan@psu.edu

% REVISION HISTORY:
%
% 2025_11_07 by Sean Brennan, sbrennan@psu.edu
% - first write of function
%
% 2025_11_20 by Sean Brennan, sbrennan@psu.edu
% - Formatted revision lists to Markdown format
% - Fixed variable naming for clarity:
%   % * fig_+num to figNum
%
% 2025_11_22 by Sean Brennan, sbrennan@psu.edu
% - In fcn_INTERNAL_findLatestGitHubRelease
%   % * Made error handling more verbose
%   % * Added warn+ings with 'backtrace' option on

% TO-DO:
% 2025_11_20 by Sean Brennan, sbrennan@psu.edu
% - fill in to-do items here.

%% Debugging and Input checks

% Check if flag_max_speed set. This occurs if the figNum variable input
% argument (varargin) is given a number of -1, which is not a valid figure
% number.
MAX_NARGIN = 3; % The largest Number of argument inputs to the function
flag_max_speed = 0;
if (nargin==MAX_NARGIN && isequal(varargin{end},-1))
    flag_do_debug = 0; %     % Flag to plot the results for debugging
    flag_check_inputs = 0; % Flag to perform input checking
    flag_max_speed = 1;
else
    % Check to see if we are externally setting debug mode to be "on"
    flag_do_debug = 0; %     % Flag to plot the results for debugging
    flag_check_inputs = 1; % Flag to perform input checking
    MATLABFLAG_DEBUGTOOLS_FLAG_CHECK_INPUTS = getenv("MATLABFLAG_DEBUGTOOLS_FLAG_CHECK_INPUTS");
    MATLABFLAG_DEBUGTOOLS_FLAG_DO_DEBUG = getenv("MATLABFLAG_DEBUGTOOLS_FLAG_DO_DEBUG");
    if ~isempty(MATLABFLAG_DEBUGTOOLS_FLAG_CHECK_INPUTS) && ~isempty(MATLABFLAG_DEBUGTOOLS_FLAG_DO_DEBUG)
        flag_do_debug = str2double(MATLABFLAG_DEBUGTOOLS_FLAG_DO_DEBUG); 
        flag_check_inputs  = str2double(MATLABFLAG_DEBUGTOOLS_FLAG_CHECK_INPUTS);
    end
end

% flag_do_debug = 1;

if flag_do_debug
    st = dbstack; %#ok<*UNRCH>
    fprintf(1,'STARTING function: %s, in file: %s\n',st(1).name,st(1).file);
    debug_figNum = 999978;
else
    debug_figNum = [];
end
%% check input arguments
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
%   _____                   _
%  |_   _|                 | |
%    | |  _ __  _ __  _   _| |_ ___
%    | | | '_ \| '_ \| | | | __/ __|
%   _| |_| | | | |_) | |_| | |_\__ \
%  |_____|_| |_| .__/ \__,_|\__|___/
%              | |
%              |_|
% See: http://patorjk.com/software/taag/#p=display&f=Big&t=Inputs
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%

if 0 == flag_max_speed
    if flag_check_inputs == 1
        % Are there the right number of inputs?
        narginchk(2,MAX_NARGIN);

        % if nargin>=2
        %     % Check the variableTypeString input, make sure it is characters
        %     if ~ischar(variableTypeString)
        %         error('The variableTypeString input must be a character type, for example: ''Path'' ');
        %     end
        % end

    end
end

% Check to see if user specifies figNum?
flag_do_plots = 0; % Default is to NOT show plots
if (0==flag_max_speed) && (MAX_NARGIN == nargin) 
    temp = varargin{end};
    if ~isempty(temp)
        figNum = temp;
        flag_do_plots = 1;
    end
end

% Setup figures if there is debugging
if flag_do_debug
    fig_debug = 159; 
else
    fig_debug = []; %#ok<*NASGU>
end

%% Start of main code
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
%   __  __       _
%  |  \/  |     (_)
%  | \  / | __ _ _ _ __
%  | |\/| |/ _` | | '_ \
%  | |  | | (_| | | | | |
%  |_|  |_|\__,_|_|_| |_|
%
%See: http://patorjk.com/software/taag/#p=display&f=Big&t=Main
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%§


% W005: first read the tag from the releases web page, which uses no API
% request. Only if that gives nothing, ask GitHub's REST API, which allows
% just 60 requests per hour per network address (a classroom shares one).
latestReleaseStruct = fcn_INTERNAL_tagFromReleasesPage(owner, repo);

if isempty(latestReleaseStruct)
    % Construct the API URL for the latest release
    apiUrl = sprintf('https://api.github.com/repos/%s/%s/releases/latest', owner, repo);

    % Make the web request
    try
        latestReleaseStruct = webread(apiUrl);
    catch ME
        warning('backtrace','on');
        warning('Unable to find API url link - throwing error')
        error('Error fetching release information for: \n\tOwner: %s\n\tRepo: %s\n\t Error message: %s\n', owner, repo, ME.message);
        return;
    end
    latestReleaseStruct.Source = 'api';
end


%% Plot the results (for debugging)?
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
%   _____       _
%  |  __ \     | |
%  | |  | | ___| |__  _   _  __ _
%  | |  | |/ _ \ '_ \| | | |/ _` |
%  | |__| |  __/ |_) | |_| | (_| |
%  |_____/ \___|_.__/ \__,_|\__, |
%                            __/ |
%                           |___/
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%

if flag_do_plots
    % Extract and display release information
    disp(['Repository: ', owner, '/', repo]);
    if isfield(latestReleaseStruct, 'tag_name')
        disp(['Latest release version: ', latestReleaseStruct.tag_name]);
    else
        disp('Could not find tag_name in the release information.');
    end

    if isfield(latestReleaseStruct, 'name')
        disp(['Release Name: ', latestReleaseStruct.name]);
    end

    if isfield(latestReleaseStruct, 'published_at')
        disp(['Published At: ', latestReleaseStruct.published_at]);
    end

    if isfield(latestReleaseStruct, 'body')
        disp('Release Notes:');
        disp(latestReleaseStruct.body);
    end

    if isfield(latestReleaseStruct, 'Source')
        disp(['Found by: ', latestReleaseStruct.Source]);
    end
end % Ends the flag_do_plot if statement

if flag_do_debug
    fprintf(1,'ENDING function: %s, in file: %s\n\n',st(1).name,st(1).file);
end


end % Ends fcn_INTERNAL_findLatestGitHubRelease

%% fcn_INTERNAL_tagFromReleasesPage
function latestReleaseStruct = fcn_INTERNAL_tagFromReleasesPage(owner, repo)
% Reads the newest release's tag from the web page
% https://github.com/<owner>/<repo>/releases/latest, which redirects to
% .../releases/tag/<tag>. The redirect is asked for but not followed: only
% its Location header is read. This is a web page, not GitHub's REST API,
% so it does not count against the API's 60 requests per hour per network
% address (W005; tested 2026-12-03: 4 lookups, count unchanged).
% Returns [] when the page gives no tag (no release yet, no such repo, no
% network, or GitHub changes the page), so the caller can ask the API.
% (Copied from fcn_DebugTools_findLatestGitHubRelease; keep them the same.)
latestReleaseStruct = [];
pageURL = sprintf('https://github.com/%s/%s/releases/latest', owner, repo);
% "Connection: close" asks for a new connection every time (see B002 in
% fcn_DebugTools_isThisComputerOnline: a reused dead one can wait ~20 s)
request = matlab.net.http.RequestMessage('GET', ...
    matlab.net.http.HeaderField('Connection','close'));
options = matlab.net.http.HTTPOptions('MaxRedirects', 0, 'ConnectTimeout', 10);
try
    response = send(request, matlab.net.URI(pageURL), options);
catch
    return
end
locationField = getFields(response, 'Location');
if isempty(locationField)
    return
end
location = char(locationField(1).Value);
marker = '/releases/tag/';
markerIndex = strfind(location, marker);
if isempty(markerIndex)
    return
end
tagName = location(markerIndex(end)+length(marker):end);
if isempty(tagName)
    return
end
latestReleaseStruct = struct('tag_name', tagName, 'html_url', location, 'Source', 'redirect');
end % Ends fcn_INTERNAL_tagFromReleasesPage


%% fcn_INTERNAL_addSubdirectoriesToPath
function fcn_INTERNAL_addSubdirectoriesToPath(root_path, subdirectories, varargin)
% fcn_INTERNAL_addSubdirectoriesToPath
% Given a path, and a cell array of subdirectories, adds the subdirectories
% to the path, if they exist under the given path. It throws an error if
% the subdirectories do not exist
%
% FORMAT:
%
%      fcn_INTERNAL_addSubdirectoriesToPath(root_path,subdirectories, (figNum))
%
% INPUTS:
%
%      root_path: a string of the path location
% 
%      subdirectories: a cell array of strings containing subdirectories,
%      for example {'Functions','Data','Utilities'}
%
%      (OPTIONAL INPUTS)
%
%      figNum: a figure number to plot results. If set to -1, skips any
%      input checking or debugging, no figures will be generated, and sets
%      up code to maximize speed. 
%
% OUTPUTS:
%
%      (none)
%
% DEPENDENCIES:
%
%      (none)
%
% EXAMPLES:
%
% See the script: script_test_fcn_INTERNAL_addSubdirectoriesToPath
% for a full test suite.
%
% This function was written on 2022_03_27 by S. Brennan 
% Questions or comments? sbrennan@psu.edu

% REVISION HISTORY:
% 
% 2022_03_27 by Sean Brennan, sbrennan@psu.edu
% - first write of the code
% 
% 2025_11_12 by Sean Brennan, sbrennan@psu.edu
% - Updated debug flags
% - Added figNum input
% - Fixed variable naming for clarity:
%   % * input_variable to inputVariable
%
% 2025_11_20 by Sean Brennan, sbrennan@psu.edu
% - Formatted revision lists to Markdown format
% - Fixed variable naming for clarity:
%   % * fig_+num to figNum


% TO-DO:
% 2025_11_20 by Sean Brennan, sbrennan@psu.edu
% - (none)

%% Debugging and Input checks

% Check if flag_max_speed set. This occurs if the figNum variable input
% argument (varargin) is given a number of -1, which is not a valid figure
% number.
MAX_NARGIN = 3; % The largest Number of argument inputs to the function
flag_max_speed = 0;
if (nargin==MAX_NARGIN && isequal(varargin{end},-1))
    flag_do_debug = 0; %     % Flag to plot the results for debugging
    flag_check_inputs = 0; % Flag to perform input checking
    flag_max_speed = 1;
else
    % Check to see if we are externally setting debug mode to be "on"
    flag_do_debug = 0; %     % Flag to plot the results for debugging
    flag_check_inputs = 1; % Flag to perform input checking
    MATLABFLAG_DEBUGTOOLS_FLAG_CHECK_INPUTS = getenv("MATLABFLAG_DEBUGTOOLS_FLAG_CHECK_INPUTS");
    MATLABFLAG_DEBUGTOOLS_FLAG_DO_DEBUG = getenv("MATLABFLAG_DEBUGTOOLS_FLAG_DO_DEBUG");
    if ~isempty(MATLABFLAG_DEBUGTOOLS_FLAG_CHECK_INPUTS) && ~isempty(MATLABFLAG_DEBUGTOOLS_FLAG_DO_DEBUG)
        flag_do_debug = str2double(MATLABFLAG_DEBUGTOOLS_FLAG_DO_DEBUG); 
        flag_check_inputs  = str2double(MATLABFLAG_DEBUGTOOLS_FLAG_CHECK_INPUTS);
    end
end

% flag_do_debug = 1;

if flag_do_debug
    st = dbstack; %#ok<*UNRCH>
    fprintf(1,'STARTING function: %s, in file: %s\n',st(1).name,st(1).file);
    debug_figNum = 999978; 
else
    debug_figNum = []; 
end

%% check input arguments
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
%   _____                   _
%  |_   _|                 | |
%    | |  _ __  _ __  _   _| |_ ___
%    | | | '_ \| '_ \| | | | __/ __|
%   _| |_| | | | |_) | |_| | |_\__ \
%  |_____|_| |_| .__/ \__,_|\__|___/
%              | |
%              |_|
% See: http://patorjk.com/software/taag/#p=display&f=Big&t=Inputs
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%

if 0 == flag_max_speed
    if flag_check_inputs == 1
        % Are there the right number of inputs?
        narginchk(2,MAX_NARGIN);

        % if nargin>=2
        %     % Check the variableTypeString input, make sure it is characters
        %     if ~ischar(variableTypeString)
        %         error('The variableTypeString input must be a character type, for example: ''Path'' ');
        %     end
        % end

    end
end


% Check to see if user specifies figNum?
flag_do_plots = 0; % Default is to NOT show plots
if (0==flag_max_speed) && (MAX_NARGIN == nargin) 
    temp = varargin{end};
    if ~isempty(temp)
        figNum = temp; 
        flag_do_plots = 1;
    end
end




%% Start of main code
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
%   __  __       _
%  |  \/  |     (_)
%  | \  / | __ _ _ _ __
%  | |\/| |/ _` | | '_ \
%  | |  | | (_| | | | | |
%  |_|  |_|\__,_|_|_| |_|
%
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%


% add necessary directories
if isempty(subdirectories)
    if(exist(root_path,'dir'))
        addpath(root_path);
    else % Throw an error?
        error('There was an attempt to add directory: \n%s \nto the path but the subdirectory does not exist. Suggest checking the README file to ensure correct folders are included.',...
            root_path);
    end
else
    for ith_subdirectory = 1:length(subdirectories)
        subdirectory_name = subdirectories{ith_subdirectory};
        if(exist([root_path, filesep,  subdirectory_name],'dir'))
            addpath(genpath([root_path, filesep, subdirectory_name]))
        else % Throw an error?
            error('There was an attempt to add subdirectory: \n%s \nto the path: \n%s\nbut the subdirectory does not exist. Suggest checking the README file to ensure correct folders are included.',...
                subdirectory_name,root_path);
        end
    end
end


%% Plot the results (for debugging)?
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
%   _____       _
%  |  __ \     | |
%  | |  | | ___| |__  _   _  __ _
%  | |  | |/ _ \ '_ \| | | |/ _` |
%  | |__| |  __/ |_) | |_| | (_| |
%  |_____/ \___|_.__/ \__,_|\__, |
%                            __/ |
%                           |___/
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
if 1 == flag_do_plots
    %     figure(figNum);
    %     clf;
    %     hold on;
    %     grid on;
    %
    %        
    
end % Ends the flag_do_plot if statement

if flag_do_debug
    fprintf(1,'ENDING function: %s, in file: %s\n\n',st(1).name,st(1).file); 
end

end % Ends fcn_INTERNAL_addSubdirectoriesToPath

