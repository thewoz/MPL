/*
 * GNU GENERAL PUBLIC LICENSE
 *
 * Copyright (C) 2017-2026
 * Created by Leonardo Parisi (leonardo.parisi[at]gmail.com)
 *
 * This program is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, either version 3 of the License.
 *
 * This program is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the
 * GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with this program.  If not, see <https://www.gnu.org/licenses/>.
 */

#ifndef _H_MPL_IO_STDIO_H_
#define _H_MPL_IO_STDIO_H_

#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <cstdarg>
#include <cerrno>
#include <climits>     // PATH_MAX

#include <vector>
#include <string>
#include <string_view>
#include <algorithm>
#include <iterator>
#include <fstream>
#include <filesystem>
#include <system_error>

#include <fcntl.h>     // fcntl(F_GETPATH)
#include <unistd.h>    // getuid, readlink, close
#include <pwd.h>       // getpwuid

#include <mpl/core/stdlib.hpp>


//*****************************************************************************/
// mpl::io
//*****************************************************************************/
// I percorsi sono std::string: una stringa letterale o un char * si
// convertono da soli, quindi ogni funzione ha una sola forma.
namespace mpl::io {

  //*****************************************************************************/
  // util
  //*****************************************************************************/
  namespace util {

    //*****************************************************************************/
    // homeDirectory
    //*****************************************************************************/
    // La variabile HOME, come fa la shell; se manca, la home dell'utente
    // secondo il sistema.
    inline std::string homeDirectory() {

      const char * home = std::getenv("HOME");

      if(home != nullptr && home[0] != '\0') return home;

      const struct passwd * pw = getpwuid(getuid());

      if(pw == nullptr) {
        fprintf(stderr, "mpl::io::expandPath() error: cannot find the home directory\n");
        abort();
      }

      return pw->pw_dir;

    }

  } // end namespace util

  //****************************************************************************/
  // remove()
  //****************************************************************************/
  inline bool remove(const std::string & path) {
  
    namespace fs = std::filesystem;

    std::error_code ec;

    if(!fs::exists(path, ec)) {
      fprintf(stderr, "mpl::io::remove() error: the path '%s' does not exist\n", path.c_str());
      return false;
    }

    if(fs::is_directory(path, ec)) {
      // Rimuove la directory e tutto il suo contenuto
      fs::remove_all(path, ec);
    } else {
      // Rimuove un singolo file
      fs::remove(path, ec);
    }

    if(ec) {
      fprintf(stderr, "mpl::io::remove() error: cannot remove '%s': %s\n", path.c_str(), ec.message().c_str());
      return false;
    }

    return true;
  
  }


  //****************************************************************************/
  // isToSkip
  //****************************************************************************/
  // Vero per una riga vuota, di soli spazi o di commento ('#').
  inline bool isToSkip(std::string_view line) {

    for(char c : line) {

      if(std::isspace((unsigned char)c)) continue;

      return c == '#';

    }

    return true;

  }

  //*****************************************************************************/
  // expandPath
  //*****************************************************************************/
  // Restituisce il percorso assoluto e normalizzato: espande "~" e "~/...",
  // completa i percorsi relativi con la cartella corrente, toglie "." ".."
  // e le barre doppie o finali. I link simbolici vengono risolti per la parte
  // del percorso che esiste (std::filesystem::weakly_canonical): il percorso
  // puo' quindi non esistere ancora.
  [[nodiscard]] inline std::string expandPath(const std::string & path) {

    namespace fs = std::filesystem;

    fs::path expanded;

    if(path == "~")                    expanded = util::homeDirectory();
    else if(path.rfind("~/", 0) == 0)  expanded = fs::path(util::homeDirectory()) / path.substr(2);
    else                               expanded = path;

    std::error_code ec;

    fs::path absolute = fs::absolute(expanded, ec);

    if(ec) {
      fprintf(stderr, "mpl::io::expandPath() error: cannot resolve '%s': %s\n", path.c_str(), ec.message().c_str());
      abort();
    }

    fs::path canonical = fs::weakly_canonical(absolute, ec);

    // se il filesystem non risponde (permessi, ...) resta la forma lessicale
    if(ec) canonical = absolute.lexically_normal();

    std::string result = canonical.string();

    // niente barra finale, tranne che per la radice
    while(result.size() > 1 && result.back() == '/') result.pop_back();

    return result;

  }

  //*****************************************************************************/
  // getParts
  //*****************************************************************************/
  inline std::vector<std::string> getParts(const std::filesystem::path& path) {
    
    std::vector<std::string> parts;
    
    for(const auto & part : path)
      parts.push_back(part.string());
    
    return parts;
    
  }



  //*****************************************************************************/
  // basename
  //*****************************************************************************/
  inline std::string basename(const std::string & filename) {

    return std::filesystem::path(filename).filename().string();

  }


  //*****************************************************************************/
  // openTempFile
  //*****************************************************************************/
  // Crea un file nuovo nella cartella temporanea del sistema e lo apre;
  // outPath riceve il suo percorso. Restituisce nullptr se non ci riesce.
  inline FILE * openTempFile(std::string & outPath, const std::string & mode = "w") {

    std::error_code ec;

    std::filesystem::path folder = std::filesystem::temp_directory_path(ec);

    if(ec) {
      fprintf(stderr, "mpl::io::openTempFile() error: cannot find the temporary directory: %s\n", ec.message().c_str());
      return nullptr;
    }

    // mkstemp sostituisce le XXXXXX e crea il file in modo atomico
    std::string path = (folder / "mpl_XXXXXX").string();

    int fd = mkstemp(path.data());

    if(fd == -1) {
      fprintf(stderr, "mpl::io::openTempFile() error: cannot create the temporary file: %s\n", strerror(errno));
      return nullptr;
    }

    outPath = path;

    FILE * file = fdopen(fd, mode.c_str());

    if(file == nullptr) {
      fprintf(stderr, "mpl::io::openTempFile() error: cannot open the temporary file: %s\n", strerror(errno));
      ::close(fd);
    }

    return file;

  }


  //*****************************************************************************/
  // isDirectory
  //*****************************************************************************/
  inline bool isDirectory(const std::string & path) {

    std::error_code ec;

    bool result = std::filesystem::is_directory(path, ec);

    if(ec) {
      fprintf(stderr, "mpl::io::isDirectory() error: cannot stat the path '%s': %s\n", path.c_str(), ec.message().c_str());
      abort();
    }

    return result;

  }


  //*****************************************************************************/
  // exists
  //*****************************************************************************/
  inline bool exists(const std::string & path) {

    std::error_code ec;

    return std::filesystem::exists(expandPath(path), ec);

  }


  //*****************************************************************************/
  // isFile
  //*****************************************************************************/
  inline bool isFile(const std::string & path){

    std::error_code ec;

    bool result = std::filesystem::is_regular_file(path, ec);

    if(ec) {
      fprintf(stderr, "mpl::io::isFile() error: cannot stat the path '%s': %s\n", path.c_str(), ec.message().c_str());
      abort();
    }

    return result;

  }


  //****************************************************************************/
  // cp
  //****************************************************************************/
  // Copia inputFile nella cartella outputFolder, col nome outputFileName;
  // un file gia' presente viene sovrascritto.
  inline void cp(const std::string & inputFile, const std::string & outputFolder, const std::string & outputFileName) {

    const std::string source      = expandPath(inputFile);
    const std::string destination = expandPath(outputFolder + "/" + outputFileName);

    std::error_code ec;

    std::filesystem::copy_file(source, destination, std::filesystem::copy_options::overwrite_existing, ec);

    if(ec) {
      fprintf(stderr, "mpl::io::cp() error: cannot copy '%s' to '%s': %s\n", source.c_str(), destination.c_str(), ec.message().c_str());
      abort();
    }

  }

  //****************************************************************************/
  // cp
  //****************************************************************************/
  // Copia inputFile nella cartella outputFolder, con lo stesso nome.
  inline void cp(const std::string & inputFile, const std::string & outputFolder) {

    cp(inputFile, outputFolder, basename(inputFile));

  }

  //*****************************************************************************/
  // open
  //*****************************************************************************/
  inline FILE * open(const std::string & filepath, const std::string & mode) {

    const std::string absolutePath = expandPath(filepath);

    // in lettura fopen apre anche una cartella senza dare errore, e poi il
    // file risulta vuoto: meglio fermarsi subito
    std::error_code ec;

    if(std::filesystem::is_directory(absolutePath, ec)) {
      fprintf(stderr, "mpl::io::open() error: '%s' is a folder, not a file\n", absolutePath.c_str());
      abort();
    }

    FILE * file = fopen(absolutePath.c_str(), mode.c_str());

    if(file == nullptr) {
      fprintf(stderr, "mpl::io::open() error: cannot open file '%s': %s\n", absolutePath.c_str(), strerror(errno));
      abort();
    }

    return file;

  }

  //*****************************************************************************/
  // close
  //*****************************************************************************/
  inline void close(FILE * file) {
    
    if(file != nullptr) {
      fclose(file);
    } else { /* fprintf(stderr, "no file to close\n");*/ }
    
  }
  
  //*****************************************************************************/
  // readLine
  //*****************************************************************************/
  // Legge una riga di qualunque lunghezza, compreso il carattere di fine riga
  // (come fgets). Restituisce false quando il file e' finito.
  inline bool readLine(FILE * file, std::string & line) {

    line.clear();

    // l'ultima riga puo' non avere il fine riga: la volta dopo il file e' gia' finito
    if(feof(file) || ferror(file)) return false;

    char chunk[1024];

    while(fgets(chunk, sizeof(chunk), file) != nullptr) {

      line += chunk;

      if(line.back() == '\n') return true;

    }

    return !line.empty();

  }

  //*****************************************************************************/
  // dirname
  //*****************************************************************************/
  inline std::string dirname(const std::string & filename) {

    std::string parent = std::filesystem::path(filename).parent_path().string();

    // No directory component: fall back to the current directory.
    return parent.empty() ? "." : parent;

  }
  
  //*****************************************************************************/
  // extension
  //*****************************************************************************/
  inline std::string extension(const std::string & filename){

    // std::filesystem returns the extension including the leading dot
    // (or empty if there is none): strip the dot to keep the bare suffix.
    std::string ext = std::filesystem::path(filename).extension().string();

    if(!ext.empty() && ext[0] == '.') ext.erase(0, 1);

    return ext;

  }
  

  //*****************************************************************************/
  // name
  //*****************************************************************************/
  // Il nome del file senza cartella e senza l'ultima estensione.
  inline std::string name(const std::string & filename) {

    return std::filesystem::path(filename).stem().string();

  }

  //*****************************************************************************/
  // subdirName
  //*****************************************************************************/
  // Il nome della cartella che contiene l'ultima componente del percorso:
  // "/a/b/c" -> "b"; "" se non c'e'.
  inline std::string subdirName(const std::string & filePath) {

    return std::filesystem::path(filePath).parent_path().filename().string();

  }

  
  //*****************************************************************************/
  // subdir
  //*****************************************************************************/
  inline void subdir(const std::string & path, std::vector<std::string> & dirList){

    namespace fs = std::filesystem;

    std::string dirPath = expandPath(path);

    std::error_code ec;

    fs::directory_iterator it(dirPath, ec), end;

    if(ec){
      fprintf(stderr, "mpl::io::subdir() error: cannot open the directory '%s': %s\n", dirPath.c_str(), ec.message().c_str());
      abort();
    }

    for(; it != end; it.increment(ec)) {

      const fs::directory_entry & node = *it;

      const std::string name = node.path().filename().string();

      // Keep only sub-directories whose name does not start with a dot.
      if(name[0] != '.' && node.is_directory(ec))
        dirList.push_back(name);

    }

    std::sort(dirList.begin(), dirList.end());

  }
 

  //*****************************************************************************/
  // getFilePath
  //*****************************************************************************/
  inline std::string getFilePath(FILE * file) {

      if(!file) return "";

      int fd = fileno(file);
      if(fd == -1) return "";

#if defined(__APPLE__) || defined(MACOSX)
      // macOS: no /proc, use fcntl(F_GETPATH)
      char realPath[PATH_MAX];
      if(fcntl(fd, F_GETPATH, realPath) != -1)
        return std::string(realPath);
#else
      // Linux: resolve the /proc/self/fd symlink
      char path[PATH_MAX];
      snprintf(path, sizeof(path), "/proc/self/fd/%d", fd);

      char realPath[PATH_MAX];
      ssize_t len = readlink(path, realPath, sizeof(realPath) - 1);
      if(len != -1) {
          realPath[len] = '\0';
          return std::string(realPath);
      }
#endif

      return "";
  }
  
  //*****************************************************************************/
  // ls
  //*****************************************************************************/
  inline void ls(const std::string & path, std::vector<std::string> & filesList, const std::string & fileExtension){

    namespace fs = std::filesystem;

    std::string dirPath = expandPath(path);

    std::error_code ec;

    fs::directory_iterator it(dirPath, ec), end;

    if(ec){
      fprintf(stderr, "mpl::io::ls() error: cannot open the directory '%s': %s\n", dirPath.c_str(), ec.message().c_str());
      abort();
    }

    for(; it != end; it.increment(ec)) {

      const fs::directory_entry & node = *it;

      const std::string name = node.path().filename().string();

      // Skip names starting with a dot.
      if(name.empty() || name[0] == '.') continue;

      // Keep only regular files (symlinks to regular files included).
      if(!node.is_regular_file(ec)) continue;

      // Filter by extension (unless the filter is '*').
      if(fileExtension[0] != '*' && extension(name) != fileExtension) continue;

      std::string filePath = dirPath;
      filePath += '/';
      filePath += name;

      filesList.push_back(filePath);

    }

    std::sort(filesList.begin(), filesList.end());

  }

  //*****************************************************************************/
  // dirmk
  //*****************************************************************************/
  // Crea la cartella e quelle intermedie che mancano, con permessi 0755.
  // Restituisce 0, oppure -1 in caso di errore.
  inline int dirmk(const std::string & directory) {

    namespace fs = std::filesystem;

    const std::string path = expandPath(directory);

    std::error_code ec;

    // If the path already exists it must be a directory.
    if(fs::exists(path, ec)) {

      if(!fs::is_directory(path, ec)) {
        fprintf(stderr, "mpl::io::dirmk() error: '%s' exists but is not a directory\n", path.c_str());
        return -1;
      }

    } else {

      // Create the directory and all the missing intermediate ones.
      fs::create_directories(path, ec);

      if(ec) {
        fprintf(stderr, "mpl::io::dirmk() error: cannot create directory '%s': %s\n", path.c_str(), ec.message().c_str());
        return -1;
      }

    }

    // Enforce the 0755 permissions (owner rwx, group/others rx).
    fs::perms mode = fs::perms::owner_all   |
                     fs::perms::group_read  | fs::perms::group_exec |
                     fs::perms::others_read | fs::perms::others_exec;

    fs::permissions(path, mode, ec);

    if(ec) {
      fprintf(stderr, "mpl::io::dirmk() error: chmod('%s') failed: %s\n", path.c_str(), ec.message().c_str());
      return -1;
    }

    return 0;

  }

  //*****************************************************************************/
  // dirmk
  //*****************************************************************************/
  // Forma printf: dirmk("%s/run_%03d", folder.c_str(), index). Serve almeno
  // un argomento dopo il formato: un percorso gia' pronto va passato come
  // std::string, cosi' un suo eventuale '%' non viene interpretato.
  template <class First, class ... Rest>
  inline int dirmk(const char * format, First first, Rest ... rest) {

    const int length = std::snprintf(nullptr, 0, format, first, rest ...);

    if(length < 0) {
      fprintf(stderr, "mpl::io::dirmk() error: invalid format '%s'\n", format);
      return -1;
    }

    std::string path((size_t)length, '\0');

    std::snprintf(path.data(), (size_t)length + 1, format, first, rest ...);

    return dirmk(path);

  }

//*****************************************************************************/
// areFilesEqual
//*****************************************************************************/
inline bool areFilesEqual(const std::string & file1, const std::string & file2) {

  std::ifstream f1(file1, std::ios::binary | std::ios::ate);
  std::ifstream f2(file2, std::ios::binary | std::ios::ate);

  if(!f1.good() || !f2.good()) return false;

  // Different sizes cannot be equal.
  if(f1.tellg() != f2.tellg()) return false;

  f1.seekg(0); f2.seekg(0);

  return std::equal(std::istreambuf_iterator<char>(f1), std::istreambuf_iterator<char>(),
                    std::istreambuf_iterator<char>(f2));

}

} // namespace mpl::io


#endif // _H_MPL_IO_STDIO_H_
